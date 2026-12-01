#include "ui_main.h"
#include "sensor_registry.h"
#include "ui_strings.h"
#include "ui_font.h"
#include "node_hub.h"
#include "can_bridge.h"
#include "wifi_sta.h"
#include "cloud_link.h"
#include "device_config.h"
#include "stats_store.h"
#include "sd_storage.h"
#include "sd_guard.h"
#include "web_auth.h"
#include "photo_storage.h"
#include "storage_mgr.h"
#include "sens_kind_store.h"
#include "sd_health.h"
#include "flash_usage.h"
#include "photo_rx.h"
#include "ui_log.h"
#include "dev_log.h"
#include "rtc_sync.h"
#include "esp_heap_caps.h"
#include "esp_jpeg_dec.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include <math.h>
#include "esp_wifi.h"
#include "esp_lv_adapter.h"
#include "lvgl.h"
#include "misc/cache/instance/lv_image_cache.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "memdiag.h"
#include "ch422g.h"   /* 2026-09-29 — 화면 끄기(백라이트 = CH422G IO2) */
#include "web_session.h"
#include "notify.h"

static const char *TAG = "UI";

/* 벤더 lv_demo_widgets 내부 함수/전역 — 로고 타이틀 스타일(style_text_muted)은 계속 씀.
 * 통계 탭의 Analytics 위젯은 로그박스로 교체함(2026-08-01, 사용자 지시). 공개
 * 헤더(lv_demos.h)엔 없고 데모 내부 전용 헤더에만 선언돼 있어서 직접 extern 선언해서 씀. */
extern void lv_demo_widgets_components_init(void);
extern lv_obj_t *lv_demo_widgets_title_create(lv_obj_t *parent, const char *text);
extern lv_style_t style_text_muted;

/* 2026-09-08(사용자 재설계) — lv_tabview 제거, 단일 주화면 구조. s_main_screen이 화면
 * 전체의 루트, s_top_bar가 그 첫 자식(구 tab_bar 자리) */
static lv_obj_t *s_main_screen = NULL;
static lv_obj_t *s_top_bar     = NULL;
static lv_obj_t *s_logo_title = NULL;   /* "플렉스팜/FlexFarm" — 언어 전환 시 갱신 필요 */
static lv_obj_t *s_lang_label = NULL;
static lv_obj_t *s_btn_ko = NULL;
static lv_obj_t *s_btn_en = NULL;

/* 2026-09-08 — 상단바 좌측 시각/네트워크 컨트롤(구 s_clock_label 하나였던 걸 분리) */
static lv_obj_t *s_time_ctrl_label    = NULL;
static lv_obj_t *s_network_ctrl_label = NULL;

/* 2026-09-08 — 상단바 설정 버튼(구 탭바 버튼 대체). 통계 버튼은 없앰(사용자 지시 —
 * "센서 판넬 Sensor 역상을 누르면 열리게") — cb_stats_btn_tap은 그 트리거로 재사용됨 */
static lv_obj_t *s_settings_btn     = NULL;
static lv_obj_t *s_settings_btn_lbl = NULL;

/* 상태 아이콘 정상/경고/에러 3단계 — 확인 안 한 실패(메모리/통신)가 하나라도 있으면 경고/
 * 에러 아이콘으로 바뀜(2026-08-01, 사용자 지시). 토스트는 몇 초 뒤 사라지지만 이 아이콘은
 * 세션 내내(재부팅 전까지) 남아있어서 "한 번이라도 실패가 있었다"를 계속 알려줌.
 * 2026-08-11, 사용자 지시로 에러/워닝 두 심각도로 분리 — 에러=확인해도 아이콘 유지(재부팅
 * 전까지 안 없어짐), 워닝=팝업으로 확인하면 그 즉시 아이콘 원상복구. 둘 다 활성이면 더
 * 심각한 에러가 우선. 2026-09-08 재설계 — 이진 토글(로고/노랑삼각형)이었던 걸 3개 독립
 * 위젯(녹색원/노랑삼각형/빨강원)으로 확장, 어느 게 보일지는 update_logo_warning_display()가
 * 매번 다시 계산 */
static lv_obj_t *s_status_normal  = NULL;
static lv_obj_t *s_status_warning = NULL;
static lv_obj_t *s_status_error   = NULL;
static bool      s_error_active = false;
static bool      s_warn_active  = false;
/* 2026-09-11(SD 신뢰성 재설계, 사용자 지시: "그럼 상태 버튼이 빨간색으로 되야하는 중대한
 * 에러야") — SD 읽기/쓰기 I/O 실패 회로차단기. s_error_active와 달리 재연결/포맷으로 실제
 * 해소되면 false로 되돌아갈 수 있음(단, 다른 에러가 하나라도 있으면 그쪽 정책대로 계속
 * 빨강 유지 — update_logo_warning_display()에서 OR 조건으로 합쳐짐). 정의는 SD 상태/복구
 * 섹션(mark_sd_io_fail 등)에 있고 여기서는 update_logo_warning_display()가 값만 읽음 */
static bool      s_sd_io_fail_active = false;

/* 상단 에러 토스트 — 진행팝업(create_modal)과 달리 배경을 안 가리고 입력도 안 막음,
 * 몇 초 뒤 자동으로 없어짐 */
static lv_obj_t *s_toast = NULL;
static uint32_t  s_toast_expire_ms = 0;

/* 그룹박스 — 제목이 있는 판넬(내용 없어도 제목은 항상 있음) */
static lv_obj_t *s_group_title[STR_GROUP_SYSTEM - STR_GROUP_CNTL + 1];

/* 상황판 판넬 3개(요약/측정기/카메라) — refresh_lang_texts()가 참조하므로 그 정의보다
 * 먼저 선언돼야 함(파일 스코프 static은 선언 지점 이후부터만 참조 가능) */
static lv_obj_t          *s_dash_title[4];  /* 0=요약, 1=측정기, 2=카메라, 3=전원제어(2026-09-16) */
static bool               s_camera_selectable_prev = false;  /* 2026-09-22 — refresh_dashboard()가 매 틱 갱신.
                                                                  build_camera_tab()이 팝업 여는 순간 toolbar/
                                                                  split_row를 바로 보일지 판단하는 용도(라이브
                                                                  연결 or SD 이력 카메라 중 하나라도 있으면 true) */
static lv_obj_t          *s_web_url_label       = NULL;  /* 2026-08-21 — 요약 맨 윗줄, 웹 대시보드 접속 URL(사용자 지시) */
static lv_obj_t          *s_web_row             = NULL;  /* 2026-09-09 — "Web " 접두문구+URL 둘로 분리(접두문구는 밑줄 없음) 위 행 래퍼 */
static lv_obj_t          *s_web_prefix_label    = NULL;
static lv_obj_t          *s_web_net_label       = NULL;  /* 2026-12-01(사용자 결정) — 같은 줄의 "인터넷" 링크(로컬 링크는 s_web_url_label) */
static lv_obj_t          *s_mem_status_label    = NULL;  /* 2026-08-21 — 요약 둘째줄, 여유 메모리 상시 표시(사용자 지시) */
static lv_obj_t          *s_flash_usage_label = NULL;   /* 2026-10-15 — SD 줄 아래, 내부 플래시 영역별 사용량(개발·시험용) */
static lv_obj_t          *s_storage_status_label = NULL;  /* 2026-09-10 — 메모리 줄 바로 아래, SD Storage(Picture/Measure/Total) 상시 표시(사용자 설계) */
/* 2026-09-15(사용자 지시로 제거) — Summary 실시간 순시치 4라벨(s_summary_live_*)은
 * Sensor 판넬 행별 T/H/C/A 표시로 대체됨 */
static lv_obj_t          *s_sensor_empty        = NULL;
static lv_obj_t          *s_camera_empty        = NULL;
static lv_obj_t          *s_camera_content      = NULL;  /* 카메라 판넬 툴바 — 아래 split_row와 함께 토글 */
static lv_obj_t          *s_camera_split_row    = NULL;
/* 2026-09-08(카메라 팝업 추출) — camera_box 자체(팝업 열고닫을 때 toolbar/split_row를
 * 여기로/팝업으로 재부모화하는 데 씀), 그리고 팝업이 닫혀있는 평상시 주화면에 남는
 * "연결된 카메라" 목록(요약판넬과 동일한 행 패턴, s_camera_list라는 이름은 설정탭 카메라
 * 발견 리스트가 이미 씀 — 충돌 피하려고 s_camera_dash_* 접두어 사용) */
static lv_obj_t          *s_camera_box          = NULL;
static lv_obj_t          *s_camera_dash_list    = NULL;
static lv_obj_t          *s_camera_photo_label  = NULL;
static lv_obj_t          *s_camera_capture_lbl  = NULL;
static lv_obj_t          *s_camera_capture_btn  = NULL;  /* 2026-09-22 — 라이브 연결 없을 때 비활성화(사용자 지시) */
static lv_obj_t          *s_camera_renew_lbl    = NULL;
static lv_obj_t          *s_camera_renew_btn    = NULL;  /* 2026-09-04 — 웹 합성용(버튼 자체를
                                                              찾아 탭 이벤트를 보내야 해서 저장) */
static lv_obj_t          *s_camera_delete_all_lbl = NULL;
static lv_obj_t          *s_list_title          = NULL;
static lv_obj_t          *s_list_info_label     = NULL;  /* "N개(Pic.)  XX%" — 목록 제목 오른쪽 */
static lv_obj_t          *s_picture_title       = NULL;
static lv_obj_t          *s_photo_list          = NULL;  /* 목록 판넬 — 설정탭 CAM 발견 리스트(s_camera_list)와는 다른 위젯 */
static lv_obj_t          *s_photo_box           = NULL;  /* 사진 판넬 — 사진 오면 이 안의 라벨을 lv_image로 교체 */
static lv_obj_t          *s_photo_image         = NULL;  /* s_photo_box 안의 lv_image(사진 오기 전엔 NULL) */
/* 2026-08-21 — 내부(비-PSRAM) DRAM이 httpd_start 실패(5005)를 겪을 만큼 빠듯했던 걸 실기로
 * 확인 — PSRAM으로 옮김(ui_init()에서 할당) */
static node_hub_node_t *s_dash_nodes = NULL;
static node_hub_node_t *s_dash_nodes_prev = NULL;
static int                s_dash_count_prev = -1;  /* -1: 아직 비교 대상 없음(첫 실행은 항상 그림) */

/* 2026-09-08(카메라 팝업 추출 — 주화면 카메라판넬에 남는 목록) — CAM 노드만 필터링해서
 * 보여줌 */
static lv_obj_t *s_camera_dash_row_objs[NODE_HUB_MAX_NODES];
static uint8_t   s_camera_dash_row_macs[NODE_HUB_MAX_NODES][6];
static char      s_camera_dash_row_names[NODE_HUB_MAX_NODES][ESP_NOW_LINK_NAME_LEN];  /* 항상 진짜 장치명(ID) */
/* 2026-09-09(사용자 설계 — "장치명 배열에 Alias field를 추가하는 게 맞아보이는데") — name과
 * 나란히, 같은 dash_changed 시점에 채워지는 표시용 Alias(없으면 빈 문자열). name을 절대
 * 덮어쓰지 않음 — build_device_popup() 등 ID가 필요한 곳은 항상 name을 씀 */
static char      s_camera_dash_row_alias[NODE_HUB_MAX_NODES][DEVICE_CONFIG_ALIAS_MAX_LEN];
static int       s_camera_dash_row_count = 0;
static char      s_camera_dash_row_last_text[NODE_HUB_MAX_NODES][96];
static lv_obj_t *s_camera_dash_row_signal[NODE_HUB_MAX_NODES];

/* 2026-09-08(연결 기능 주화면 이관) — Sensor 판넬에 남는 "연결됨" 목록, 카메라 대시 목록과
 * 완전히 동일한 패턴 + 측정주기(개별설정값) 표시만 추가 */
static lv_obj_t          *s_sensor_dash_list    = NULL;
/* "대기중" 소제목 2개(2026-09-08) — refresh_lang_texts에서 갱신하려면 전역이어야 함
 * (s_stats_table_header_lbl과 동일 이유). 2026-09-09(사용자 지시 — "connected 표기는
 * 필요 없어 보여") — "연결됨" 표제는 제거, 목록 자체로 충분 */
static lv_obj_t          *s_sensor_pending_lbl   = NULL;
static lv_obj_t          *s_camera_pending_lbl   = NULL;
static lv_obj_t *s_sensor_dash_row_objs[NODE_HUB_MAX_NODES];
static uint8_t   s_sensor_dash_row_macs[NODE_HUB_MAX_NODES][6];
static char      s_sensor_dash_row_names[NODE_HUB_MAX_NODES][ESP_NOW_LINK_NAME_LEN];  /* 항상 진짜 장치명(ID) */
static char      s_sensor_dash_row_alias[NODE_HUB_MAX_NODES][DEVICE_CONFIG_ALIAS_MAX_LEN];  /* 표시용, name과 별도(위 카메라 배열 주석 참고) */
static int       s_sensor_dash_row_count = 0;
static char      s_sensor_dash_row_last_text[NODE_HUB_MAX_NODES][96];
static lv_obj_t *s_sensor_dash_row_signal[NODE_HUB_MAX_NODES];
/* 2026-09-15(사용자 설계 — "각 센서별로 T, H, C, A로 값을 표기") — 설명 라벨(왼쪽, 자연폭)과
 * 별개로 실제 채널값(오른쪽, flex_grow+우정렬)을 담는 두번째 라벨. ">" 슈브런 바로 앞까지
 * 밀착시켜야 해서(사용자 지시) 라벨을 쪼갬 */
static lv_obj_t *s_sensor_dash_row_value[NODE_HUB_MAX_NODES];
static char      s_sensor_dash_row_last_value_text[NODE_HUB_MAX_NODES][96];

/* 2026-09-16(SR/Power Control) — Sens/CAM과 달리 페어링이 아니라 콘 고정 GPIO 2개(항상
 * 존재, project_cntl_sr_power_control_plan_2026_09_15 참고). 그래서 sens_dash처럼 "대상
 * 목록을 매번 재구성"할 필요 없이 ui_init()에서 딱 한 번 2행을 만들고, 주기적으로 텍스트만
 * 갱신 */
static lv_obj_t *s_power_dash_row_label[POWER_RELAY_COUNT];
static lv_obj_t *s_power_dash_row_status[POWER_RELAY_COUNT];
/* 2026-09-17(사용자 지시 — "센서처럼 설정된 값이 나열되야되") — Sensor 판넬의 값 라벨과
 * 동일 패턴(라벨은 고정폭, value는 flex_grow+우측정렬로 ">" 앞까지 밀착) */
static lv_obj_t *s_power_dash_row_value[POWER_RELAY_COUNT];
static lv_obj_t *s_power_dash_row_signal[POWER_RELAY_COUNT];
static lv_obj_t *s_power_dash_row[POWER_RELAY_COUNT];        /* 2026-11-18 — 줄 자체(원격은 연결된 자리만 보임) */
static lv_obj_t *s_power_remote_title = NULL;                 /* "원격" 소제목 — 원격 줄이나 대기 기기가 있을 때만 */
static lv_obj_t *s_power_wait_list = NULL;                    /* 대기 중인 원격 기기 */
static node_hub_node_t *s_power_wait_nodes = NULL;            /* 대기 줄 user_data(PSRAM, 다시 그릴 때까지 유지) */
static node_hub_node_t *s_power_wait_tmp = NULL;
static int s_power_wait_count_prev = -1;   /* 2026-10-18 — 원격릴레이만(나머지는 같은 폭의 빈칸 — 글자 시작 맞춤) */
static lv_obj_t *s_bridge_status_label[CAN_BRIDGE_MAX_BRIDGES]; /* 2026-10-18 — 요약: 웹 줄 아래, 웹·메모리 줄과 같은 두 칸(사용자 지시) */
/* 2026-11-12 — 요약에 강제 남은 시간·돌아갈 방식이 붙어 길어져 192(잘리면 바뀐 부분을 못 알아챔). PSRAM(버퍼 규칙), 요약 판넬 만들 때 할당 */
#define POWER_DASH_ROW_TEXT_CAP 192
typedef struct {
    char last[POWER_RELAY_COUNT][POWER_DASH_ROW_TEXT_CAP];   /* 줄마다 마지막으로 그린 내용 */
    char buf[POWER_DASH_ROW_TEXT_CAP];                       /* 이번 내용(비교용) — 스택에 두지 않음 */
    char value[96];                                          /* 요약 값 칸 */
    char rem[32], ret[32], dur[24];                          /* 강제 남은 시간·돌아갈 방식 */
} power_dash_text_t;
static power_dash_text_t *s_power_dash_txt = NULL;

static uint8_t            s_selected_cam_mac[6];
static bool               s_has_selected_cam = false;  /* 지금촬영/목록/삭제 등이 쏠 대상 —
                                                            이제 "자동으로 찾은 유일한 CAM"이
                                                            아니라 "드롭다운에서 선택된 CAM"
                                                            (2026-08-05, 여러 CAM 동시 페어링
                                                            지원) */

/* CAM 선택 드롭다운(camera_toolbar 맨 앞) — 이 앱 첫 lv_dropdown 사용. 옵션 문자열의 각
 * 줄(인덱스)이 어느 mac인지는 LVGL이 몰라서 별도로 같이 들고 있어야 함 */
static lv_obj_t          *s_camera_select_dd = NULL;
static uint8_t            s_cam_dd_macs[NODE_HUB_MAX_NODES][6];
static int                s_cam_dd_count = 0;

/* 2026-09-05 — 측정 주기 Apply 대상 센서. 카메라의 상황판 드롭다운 선택기와 달리, 사용자
 * 지시("이미 있는 설정-측정기 목록 ... 선택된 센서의 값을 지정")로 설정탭의 기존 측정기
 * 목록 자체를 선택기로 재사용 — 새 위젯을 따로 안 만듦. 행을 탭하면(연결/해제 확인팝업은
 * 그대로 뜨되) 그 센서가 조용히 선택됨(cb_sensor_item_clicked 참고) */
static uint8_t            s_selected_sensor_mac[6];
static bool               s_has_selected_sensor = false;

/* 원격 설정(2026-08-08 재설계) — Cntl이 값의 주인(device_config.h), CAM은 페어링 때마다
 * 받아서 쓸 뿐 로컬 저장 안 함. 촬영주기=카메라별(지금은 선택된 CAM 하나), 응답성=시스템
 * 전체 공통. 두 행 다 [라벨][드롭다운][Apply] 인라인 — Apply는 드롭다운 값이 "마지막으로
 * 성공 적용된 값"과 달라졌을 때만 활성화(5단계 플로우, 사용자 설계). refresh_lang_texts()가
 * 이 라벨들을 참조하므로 그 함수보다 앞에 선언돼야 함(사용자 지시: "앞으로 모든 label은 그
 * 구조체에 넣어야해" — ui_str_id_t뿐 아니라 이 선언 순서 규칙도 같이 지킬 것). */
static lv_obj_t *s_capture_interval_dd    = NULL;
static lv_obj_t *s_light_test_sw          = NULL;   /* 2026-10-20 — 장치 팝업(캠)의 조명 테스트 스위치, 캠 상태 알림으로 맞춤 */
static lv_obj_t *s_light_left_lbl         = NULL;   /* 2026-11-23 — 스위치 옆 "N초 뒤 꺼짐" */
static lv_timer_t *s_light_left_timer     = NULL;   /* 팝업이 열려 있는 동안만 1초마다 */
static void light_left_refresh(void);
static lv_obj_t *s_capture_interval_label = NULL;

/* 2026-09-27(사용자 지시 — 전체화면 팝업 규칙) — 촬영주기/AGC/AEC/XCLK는 콘에 저장했다가 캠이 깨어날 때 CASK CONFIG로
 * 전달되는 값이라 적용 버튼 없이 바꾸는 즉시 저장(적용 버튼은 즉시 통신으로 실행되는 조작과 텍스트 입력에만). 팝업은 X로만
 * 닫음. 라벨의 "적용 대기/적용됨" 표시도 없앰(전체 노드용·대상 노드용 설정이 섞여 뜻이 모호) */

static lv_obj_t *s_response_interval_dd    = NULL;
static lv_obj_t *s_response_interval_label = NULL;
static lv_obj_t *s_response_help_label     = NULL;  /* 2026-08-10 — 드롭다운 선택값의 풀이
                                                        (즉시/빠름/균형/절전/최대절전 의미) */

/* 자동연결 스위치 2개(2026-09-08, 사용자 설계) — "신규 장치도 자동연결"이 켜지면 "이전 연결
 * 장치 자동연결"을 사실상 포함하므로(사용자 지적), UI로 그 종속관계를 표현: new가 켜지면
 * known은 강제로 켜진 채 비활성화(끌 수 없음) — cb_auto_connect_new_changed 참고 */
static lv_obj_t *s_auto_connect_known_switch = NULL;
static lv_obj_t *s_auto_connect_known_label  = NULL;
static lv_obj_t *s_auto_connect_new_switch   = NULL;
static lv_obj_t *s_auto_connect_new_label    = NULL;
static lv_obj_t *s_slots_label                = NULL;   /* 2026-10-28 — 설정: 센서·캠 자리 */
static void cb_option_slots_btn_tap(lv_event_t *e);

/* 2026-10-21(사용자 설계 — AI 학습용 고정 촬영) — "자동 노출/색"(AGC·AEC·AWB 함께, 예전 AGC·AEC 스위치 둘을 대신함)과 끈 때의 수동값
 * (노출 줄, 게인 배, AWB R·G·B 배) — 카메라별, 스위치는 즉시 저장, 수동값은 적용 버튼 */
static lv_obj_t *s_auto_img_switch = NULL;
static lv_obj_t *s_auto_img_label  = NULL;
static lv_obj_t *s_man_box         = NULL;
/* 수동값 칸 — 릴레이 값처럼 역상 글자를 누르면 롤러 팝업(사용자 10-21: "릴레이에서 썼던 방식"), 확인하면 바로 저장 */
static lv_obj_t *s_man_lbl[5]      = { NULL };
static lv_obj_t *s_man_roller[4]   = { NULL };
static int       s_man_roller_idx  = -1;
static const ui_str_id_t s_man_label_ids[5] = { STR_LABEL_MAN_EXPOSURE, STR_LABEL_MAN_GAIN, STR_LABEL_MAN_AWB_R, STR_LABEL_MAN_AWB_G, STR_LABEL_MAN_AWB_B };

/* XCLK 프리셋 행(2026-08-21, 화질/노이즈 진단용) — 4단계 프리셋 드롭다운, 카메라별 설정, 선택 즉시 저장 */
/* 2026-10-21(사용자 결정) — 24MHz 뺌: 두 센서 드라이버의 JPEG PLL이 XCLK 20MHz 기준이라 24MHz면 센서 클럭이 20% 빨라짐.
 * TOP(OV3660)에서 JPEG가 깨짐(불 끈 노출 시험 6장 연속), 설계 클럭(SYSCLK 50MHz)에서는 20장 모두 정상 */
static const uint32_t s_xclk_values[] = { 5, 10, 20 };
static lv_obj_t *s_xclk_dd          = NULL;
static lv_obj_t *s_xclk_label       = NULL;


/* 측정 주기 행(2026-09-05, 사용자 설계) — [라벨][드롭다운][Apply], 촬영주기와 동일 패턴.
 * 센서별 설정이라 값은 device_config의 mac 키 슬롯에 저장(device_config_get/set_sens_
 * sample_interval_sec) — 대상은 s_selected_sensor_mac(위 참고). 선택된 센서가 바뀔 때마다
 * applied_idx를 그 센서의 저장값으로 다시 맞춰야 함(카메라는 대상이 하나뿐이라 이 재조정이
 * 필요 없었음 — select_sensor() 참고) */
/* 2026-09-18 — 15(디폴트, SENS_SAMPLE_INTERVAL_SEC_DEFAULT)를 목록에 추가 — 디폴트값이
 * 프리셋에 실재하지 않으면 find_value_index()가 못 찾는 문제(오늘 지적받은 근본원인)가
 * 재발하므로, 디폴트는 항상 이 목록의 멤버여야 함 */
/* 2026-10-27(사용자 결정) — 15초(시험용)/1분/10분/30분/1시간. 운영은 10분 이상(Docs/설계_센스측정운용_2026-10-27.md) */
/* 2026-11-12(사용자 결정) — 최대 10분(릴레이 판단에 30분 안 값 3개 이상). 30분·1시간 뺌, 저장값은 device_config가 10분으로 옮김 */
static const uint32_t s_sens_measure_interval_values[] = { 15, 60, 600 };
static lv_obj_t *s_sens_measure_dd          = NULL;
static lv_obj_t *s_sens_measure_label       = NULL;

/* 네트워크 행(2026-08-29) — [라벨][독립/종속 드롭다운][우측: IP 또는 SSID 또는 찾기버튼].
 * 우측 내용은 부팅 시점이 아니라 실제 연결상태(STA는 IP를 받아야 "연결됨")에 따라 바뀔 수
 * 있어서, 두 위젯(라벨+버튼) 다 미리 만들어두고 refresh_network_right_zone()에서 매 틱
 * 보이기/숨기기만 토글(refresh_dashboard 타이머에 얹어서 재사용, ui_main.c 관례) */
static lv_obj_t *s_network_label      = NULL;
static lv_obj_t *s_network_mode_dd    = NULL;
static lv_obj_t *s_network_right_label = NULL;  /* AP모드: IP, STA모드+연결됨: SSID */
static lv_obj_t *s_network_find_btn   = NULL;   /* STA모드+미연결일 때만 보임 */
static lv_obj_t *s_network_find_lbl   = NULL;
static void refresh_network_right_zone(void);  /* fwd — refresh_dashboard(위쪽)와 행 생성부(아래쪽) 둘 다에서 씀 */
static lv_obj_t *create_row_right_cluster(lv_obj_t *row);  /* fwd — refresh_dashboard(위쪽, 대시 목록 행 화살표)와 정의부(아래쪽) 둘 다에서 씀 */

/* 2026-09-08(사용자 재설계 — "UI를 완전히 바꾸려고 해... 단일 화면") — 통계/설정은 상단바
 * 버튼이 여는 전체화면 팝업, 로그는 설정 팝업 안에 중첩(콘텐츠 바꿔치기). 상단바 버튼
 * 클릭 핸들러(cb_stats_btn_tap 등)가 호출하므로 그보다 앞서 fwd 필요 */
static void build_stats_tab(void);
static void build_option_tab(void);
static void build_log_tab(void);
static void build_record_tab(void);
static void teardown_stats_tab(void);
static void teardown_option_tab(void);
static void teardown_log_tab(void);
static void teardown_record_tab(void);
static void cb_stats_btn_tap(lv_event_t *e);
/* 2026-09-10(SD 신뢰성 재설계, [[project_cntl_sd_reliability_redesign_2026_09_10]]) — SD 자체
 * I/O 오류(fail) 발생 시 호출 — 주화면 SD 상태 표시를 갱신. 정의는 주화면 SD 상태 섹션에 있고,
 * 통계탭 회로차단기(refresh_stats_page)가 그보다 앞에서 이걸 부르므로 fwd 필요 */
static void report_sd_io_fail(const char *context);
/* 2026-09-11(사용자 지시 — "상태 버튼을 눌렀을 때... 이 팝업에서 포맷을 하든지 해야되") —
 * 재연결/포맷 버튼을 기존 에러/워닝 목록 팝업(cb_logo_warning_tap, 이 fwd보다 먼저 정의됨)
 * 안에 넣어야 해서 그보다 앞서 fwd 필요. 정의는 SD 상태/복구 섹션에 있음 */
static void cb_sd_reconnect_tap(lv_event_t *e);
static void cb_sd_format_tap(lv_event_t *e);
/* 2026-09-11(재설계 — "Resolve" 공용 버튼) — cb_logo_warning_tap(이 fwd보다 먼저 정의됨)의
 * 5008/5009 행이 씀. 정의는 SD 상태/복구 섹션에 있음 */
static void cb_sd_resolve_tap(lv_event_t *e);
/* 2026-09-11(에러목록 팝업 행별 "지우기" 재설계) — cb_dismiss_error_row/cb_dismiss_warn_row
 * (cb_logo_warning_tap 근처, 이 fwd보다 먼저 정의됨)가 씀. 정의는 SD 상태/복구 섹션에 있음 */
static void sync_error_warn_active_from_history(void);
static void cb_settings_btn_tap(lv_event_t *e);
static void cb_option_log_btn_tap(lv_event_t *e);
static void cb_network_ctrl_tap(lv_event_t *e);
/* 2026-09-08(카메라 팝업 추출) — 카메라판넬 제목이 여는 전체화면 팝업. 기존 toolbar/
 * split_row 위젯을 새로 안 만들고 재부모화(lv_obj_set_parent)만 해서 여는 방식이라
 * on_photo_result_event 등 기존 비동기 콜백을 하나도 안 건드림(위젯이 죽지 않고 그대로
 * 살아있음) */
static void build_camera_tab(void);
static void teardown_camera_tab(void);
static void cb_camera_btn_tap(lv_event_t *e);
/* 2026-09-08(연결 기능 주화면 이관) — 연결된 장치 행 탭이 여는 개별설정 팝업. select_sensor()/
 * s_sens_measure_dd 등 기존 측정주기 위젯/로직을 그대로 재사용(설정탭에서 이 팝업 안으로
 * 옮겨오는 것뿐, 로직 자체는 안 바뀜)하므로 그보다 뒤에 정의되지만 여기서 fwd 필요 */
static void build_device_popup(const uint8_t *mac, const char *name, bool is_sensor);
static void build_relay_popup(int idx);  /* 2026-09-16(SR/Power Control) */
static void relay_default_name(int idx, char *out, size_t cap);   /* 2026-10-18 — 원격릴레이 기본 이름 */
static void teardown_relay_popup(void);  /* 2026-09-17 — Apply 클릭 시 팝업 닫기용 fwd */
static void cb_power_dash_row_clicked(lv_event_t *e);
static void refresh_power_control_panel(void);
static void teardown_device_popup(void);
static void cb_camera_dash_row_clicked(lv_event_t *e);
static void cb_sensor_dash_row_clicked(lv_event_t *e);

/* 적응형 반응시간 행(2026-08-10) — 마지막 사용자 조작 후 이만큼 조용해야 CAM에 SLEEP_NOW.
 * CAM에는 전송 안 되는 Cntl 내부 판단값이라(node_hub.c 참고), Apply해도 네트워크 왕복이
 * 없어서 진행팝업 없이 즉시 반영됨(다른 두 Apply 버튼과 다른 점) */
static lv_obj_t *s_adaptive_response_dd    = NULL;
/* 2026-09-29(사용자 설계) — 설정: 화면 자동 꺼짐 드롭다운 */
static lv_obj_t *s_screen_off_label = NULL;
static lv_obj_t *s_screen_off_dd    = NULL;
static lv_obj_t *s_adaptive_response_label = NULL;
static lv_obj_t *s_adaptive_help_label     = NULL;

static lv_obj_t *s_restart_label     = NULL;
/* 2026-11-23(PIN 잠금) — 설정 시스템 그룹 PIN·자동 잠금 행(정의부는 pin_lock_init 근처) */
static lv_obj_t *s_pin_state_label   = NULL;
static lv_obj_t *s_pin_row_label     = NULL;
static lv_obj_t *s_pin_change_btn_lbl = NULL;
static lv_obj_t *s_auto_lock_label   = NULL;
static lv_obj_t *s_auto_lock_dd      = NULL;
static void pin_refresh_settings_state(void);
static void pin_restack(void);
static void pin_face_refresh_clock(void);
static lv_obj_t *create_lock_icon(lv_obj_t *parent, lv_color_t color);
static void pin_touch_activity(void);
static lv_obj_t *s_restart_btn_lbl   = NULL;

/* 수동 시각설정 행(2026-08-09, RTC 부팅 시딩 버그 수정에 이어지는 작업) — [라벨][현재
 * 시각][설정] 인라인. 현재 시각 라벨은 refresh_clock()이 로고부제 시계와 같이 1초마다
 * 갱신(언어 무관, 그냥 숫자라 refresh_lang_texts엔 등록 안 함) */
static lv_obj_t *s_time_label       = NULL;
static lv_obj_t *s_time_value_label = NULL;
static lv_obj_t *s_time_set_btn_lbl = NULL;

/* 버튼 폭 통일(2026-08-09, 사용자 지시) — 팝업 버튼 포함 전부 하나의 폭. ui_init()
 * 끝에서 그 시점까지 만들어진 메인 화면 버튼들의 실측 자연폭 중 최댓값으로 한 번 정해짐
 * (하드코딩 대신 실측 — 언어 전환/문구 변경에도 안 깨짐). add_modal_button()이 이후 뜨는
 * 모든 팝업 버튼에 이 값을 그대로 적용 */
static lv_coord_t s_action_btn_width = 0;

/* 드롭다운 옵션 문자열의 줄 순서 == 이 배열의 인덱스 순서(초 단위) — 반드시 같이 바꿀 것.
 * 2026-08-08 — "10초"를 뺐던 이유: 실기에서 자동촬영 타이머가 이 짧은 주기로 ESP-NOW
 * 활동과 겹치면 힙이 깨지는 크래시를 확인함(SD 카드 read가 원인, cam_node.c의
 * clamp_capture_interval_sec 참고).
 * 2026-09-18(SD 제거 재설계) — 그 크래시의 전제(자동촬영이 SD I/O를 하는 것) 자체가
 * 없어져서 10초/30초를 테스트용으로 다시 넣음(CAM 쪽 최소 안전값도 5초로 낮춤). 실기로
 * 오래 재현 시도해서 이상 없는지 계속 지켜볼 것 — "안 났다"를 "완전히 고쳐졌다"로
 * 성급히 단정하지 않음(이 코드베이스 원칙) */
/* 2026-10-09(사용자 결정 — 10초·30초는 개발용이었음) — 상용 주기: 끄기/1분/10분/1시간/3시간/12시간(STR_OPT_CAPTURE_INTERVAL_LIST와 같은 순서) */
/* ── 2026-10-09(실기 크래시 — Cache error·InstructionFetchError, 둘 다 LVGL 타이머 실행이 망가진 콜백 주소로 뜀) ──
 * lv_async_call()은 안에서 LVGL 타이머를 만들어 타이머 목록을 고침 → LVGL 잠금(esp_lv_adapter_lock) 없이 다른 태스크에서 부르면
 * LVGL 태스크(코어 0)와 동시에 목록을 고쳐 깨짐. 7곳이 잠금 없이 불렀고, 10-08 측정값 기록을 기록 태스크(코어 1)로 옮긴 뒤
 * 그 알림(on_stats_appended)이 LVGL과 실제로 겹치면서 크래시가 남. 다른 태스크는 ui_post()로 큐에 넣기만 하고 바로 돌아오고
 * (통신 태스크가 LVGL 잠금을 기다리며 막히지 않게), 전달 태스크가 잠금을 잡고 lv_async_call을 부름. 큐 칸은 PSRAM */
typedef struct { lv_async_cb_t cb; void *arg; } ui_post_item_t;
static QueueHandle_t s_ui_post_q = NULL;

static void ui_post_task(void *arg)
{
    (void)arg;
    ui_post_item_t it;
    for (;;) {
        if (xQueueReceive(s_ui_post_q, &it, portMAX_DELAY) != pdTRUE) continue;
        if (esp_lv_adapter_lock(-1) == ESP_OK) {
            lv_async_call(it.cb, it.arg);
            esp_lv_adapter_unlock();
        }
    }
}

static void ui_post_init(void)
{
    if (s_ui_post_q) return;
    static StaticQueue_t q_cb;
    static StaticTask_t  tcb;
    uint8_t *q_storage = heap_caps_malloc(32 * sizeof(ui_post_item_t), MALLOC_CAP_SPIRAM);
    StackType_t *stack = heap_caps_malloc(3072, MALLOC_CAP_SPIRAM);
    if (!q_storage || !stack) {
        heap_caps_free(q_storage);
        heap_caps_free(stack);
        ESP_LOGE(TAG, "ui_post alloc failed - falling back to locked direct calls");
        return;
    }
    s_ui_post_q = xQueueCreateStatic(32, sizeof(ui_post_item_t), q_storage, &q_cb);
    xTaskCreateStaticPinnedToCore(ui_post_task, "ui_post", 3072 / sizeof(StackType_t), NULL, 6, stack, &tcb, 1);
}

/* LVGL 태스크 밖에서 LVGL 쪽 일을 넘길 때 — 막히지 않음(큐가 차면 경고 후 버림) */
static void ui_post(lv_async_cb_t cb, void *arg)
{
    if (!s_ui_post_q) {
        if (esp_lv_adapter_lock(-1) == ESP_OK) {   /* 초기화 전·할당 실패 — 잠금을 잡고 바로 */
            lv_async_call(cb, arg);
            esp_lv_adapter_unlock();
        }
        return;
    }
    ui_post_item_t it = { .cb = cb, .arg = arg };
    if (xQueueSend(s_ui_post_q, &it, 0) != pdTRUE) ESP_LOGW(TAG, "ui_post queue full - UI event dropped");
}

static const uint32_t s_capture_interval_values[]  = { 0, 30, 3600, 10800, 28800, 43200 };  /* 2026-10-19(사용자 지시) — 30초는 시험용 */
/* 2026-08-10, CAM Deep Sleep 전환 — 이 값이 곧 딥슬립 사이클 길이가 되므로 절전 정도가
 * 극단적으로 갈리는 5단계로 재정의(즉시/빠름/균형/절전/최대절전). 각 값의 의미는
 * s_response_help_texts(아래)와 사용자 확인된 표 그대로 — 반드시 같이 바꿀 것.
 * 2026-08-11, 사용자 지시로 첫 단계를 1(1초마다 반복 취침)에서 0(센티널 — "아예 안 재움")
 * 으로 정정 — "즉시" 등급은 원래부터 짧은 주기로 반복 취침한다는 뜻이 아니라 딥슬립
 * 자체를 안 한다는 의도였음(오해로 1초 리터럴 값이 들어가 있었음). 0이면 CNTL은
 * SLEEP_NOW를 아예 안 보내고(node_hub.c try_send_sleep_now), CAM도 재요청 없이 그냥
 * 계속 깨있음(cam_node.c cam_node_wake_window_done) */
static const uint32_t s_response_interval_values[] = { 0, 3, 10, 30, 60 };
/* 적응형 반응시간(2026-08-10) — 10초/30초/1분/5분(2026-08-11, 사용자 지시로 5분 추가).
 * STR_OPT_ADAPTIVE_RESPONSE_LIST 순서와 반드시 같이 맞출 것 */
static const uint32_t s_adaptive_response_values[] = { 10, 30, 60, 300 };
/* 2026-09-29 — 화면 자동 꺼짐(분), STR_OPT_SCREEN_OFF_LIST와 같은 순서(0 = 끄지 않음) */
static const uint32_t s_screen_off_values[] = { 0, 1, 5, 10 };

static int find_value_index(const uint32_t *values, int count, uint32_t v)
{
    for (int i = 0; i < count; i++) if (values[i] == v) return i;
    /* 2026-08-11 버그수정 — 예전엔 못 찾으면 0을 반환했는데, 호출부(s_*_applied_idx)는
     * "-1 = 아직 모름/적용된 적 없음"을 이미 그 의미로 쓰고 있었음(선언부 주석 참고).
     * 0을 반환하면 "못 찾음"과 "인덱스 0이 진짜 적용된 값"이 구분이 안 돼서, 오늘
     * s_response_interval_values의 첫 값을 1->0으로 바꾼 뒤 예전에 저장된 값(1)이 새
     * 배열에 없어 못 찾았는데도 우연히 인덱스 0("즉시")과 같은 값으로 취급돼 Apply
     * 버튼이 처음부터 비활성 상태로 잘못 잠겨있었음(실사용 중 발견) */
    return -1;
}

/* 대시보드 썸네일(판넬) 디코드 버퍼 — 목표 해상도가 고정(320x240)이라 매번 free+새로
 * alloc 하지 않고 ui_init()에서 한 번만 잡아서 계속 재사용, 내용만 덮어쓰고 LVGL 이미지
 * 캐시만 invalidate(lv_image_cache_drop)함(2026-08-01, 사용자 지적 — 반복 사용할 버퍼는
 * 처음에 미리 잡아두고 계속 쓰는 게 맞음). 예전엔 사진 선택마다 jpeg_free_align+
 * jpeg_calloc_align을 반복해서 PSRAM 조각화의 원인이 됐었음(사진 수신버퍼를 고정
 * 크기로 바꾼 것과 같은 이유 — photo_rx.c 참고). 전체화면 뷰어(1600x960)는
 * PSRAM 예산에 안 맞아 제거함(2026-08-01, 사용자 지시) */
#define PHOTO_PANEL_BUF_CAP  ((size_t)PHOTO_PANEL_DECODE_W  * PHOTO_PANEL_DECODE_H  * 2 * 11 / 10)
static uint8_t          *s_photo_jpeg_buf = NULL;
static lv_image_dsc_t    s_photo_dsc;

/* 2026-09-19(사진목록 UI 로컬화) — 선택된 사진의 원본(비압축 해제) JPEG 바이트를 담는 버퍼.
 * 콘 SD에서 통째로 읽어온 그대로 유지(디코드는 s_photo_jpeg_buf 쪽에 별도로 함) — 웹의
 * "원본 그대로 보기"(/photo, /api/photo_fetch)가 그대로 재사용(ui_main_get_selected_photo_raw
 * 참고, "웹기생" 설계: 웹은 콘이 이미 선택해서 들고 있는 바이트를 그대로 읽어갈 뿐, 독자적으로
 * 다시 읽지 않음). 상한은 photo_rx.c의 PHOTO_RECV_BUF_CAP(수신 가능한 최대 사진 크기)과
 * 반드시 같아야 함 — 그보다 큰 사진은 애초에 콘에 도착할 수 없었음 */
/* 2026-10-20(사용자 결정 — 사진 보기 메모리) — 예전엔 부팅 때 1MB를 잡아 계속 들고 있었음. 이제 사진을 띄울 때 그 크기만큼만 잡고
 * 디코드가 끝나면 바로 놓음(웹은 ui_main_get_selected_photo_ref로 저장소에서 직접 읽음). 상한은 수신 상한과 같게 */
#define PHOTO_RAW_BUF_CAP (1024 * 1024)

/* 지금촬영 진행 팝업 — 1.명령전달/2.촬영결과/3.목록갱신 3줄(팝업 뼈대 자체는 아래 공용
 * 진행 팝업 모듈이 담당, 이 라벨 배열만 지금촬영 전용) */
static lv_obj_t   *s_capture_stage_label[3];

/* 2026-09-19(SD 제거 재설계 — 사진목록 UI 로컬화) — 콘 SD의 카메라별 폴더를 페이지 단위로
 * 읽어온 결과(photo_storage_read_page). 더 이상 CAM에게 목록을 요청하지 않음 */
/* 2026-08-21 — 내부(비-PSRAM) DRAM이 httpd_start 실패(5005)를 겪을 만큼 빠듯했던 걸 실기로
 * 확인 — 화면 표시용 목록이라 PSRAM으로 옮김(ui_init()에서 할당) */
static photo_storage_item_t *s_current_list = NULL;
static int                    s_current_list_count = 0;
#define PHOTO_LIST_PAGE_SIZE 20
static uint32_t s_photo_page_index = 0;  /* 0 = 가장 최근 페이지(stats 탭과 동일 관례) */
static lv_obj_t *s_photo_page_label     = NULL;
static lv_obj_t *s_photo_prev_btn       = NULL;
static lv_obj_t *s_photo_next_btn       = NULL;
static lv_obj_t *s_photo_jump_prev_btn  = NULL;
static lv_obj_t *s_photo_jump_next_btn  = NULL;

/* 선택 상태의 진짜 모델은 (kind,seq)(s_selected_kind/s_selected_seq) — s_selected_row는 그
 * 모델을 지금 그려진 목록 위에 표시하기 위한 뷰 캐시일 뿐(2026-08-02, 사용자 지적: "View는
 * Model의 그림자일 뿐이야"). 목록이 다시 그려지면(refresh_photo_list_ui) 행 객체는 매번 새로
 * 만들어지므로 s_selected_row 포인터는 그때마다 무효가 되지만, 선택 모델은 그대로 유지되고
 * 다시 그릴 때 그 (kind,seq)를 찾아 강조표시만 복원함.
 * 2026-09-19 — file_id 대신 photo_storage의 (kind,seq)로 재설계(로컬 SD 파일명 자체가 이미
 * kind+seq라 더 이상 CAM이 매기는 불투명 ID가 없음) */
static lv_obj_t  *s_selected_row = NULL;
static uint8_t    s_selected_kind = 0;
static uint32_t   s_selected_seq = 0;
static bool       s_has_selected_photo = false;

/* 통계 탭 로그박스 — 시리얼 모니터가 리셋을 유발하는 문제 때문에(2026-08-01) ui_log 모듈에
 * 쌓인 로그를 화면에서 직접 보는 용도로 벤더 데모(analytics 위젯) 대신 넣음 */
static lv_obj_t *s_log_container = NULL;
static lv_obj_t *s_log_label     = NULL;
static lv_obj_t *s_log_panel_title = NULL;  /* 2026-08-11 — 스크롤 안 되는 고정 제목 행, 페이지
                                                스크롤을 잡기 위한 영역. refresh_lang_texts에서 갱신 */

/* 2026-09-27(사용자 설계 — 로그 정리) — 개발 로그 판넬(예전 전력 로그 자리). dev_log 모듈이 가로챈 ESP_LOG 줄을
 * 보여줌. 위쪽 조절 줄: 저장 문턱 드롭다운 + 보기 레벨 체크박스(E/W/I/D) + 태그 필터 드롭다운 — 콘 안의 값이라
 * 적용 버튼 없이 바꾸는 즉시 반영(전체화면 팝업 규칙). 줄은 폭에 맞춰 "..."로 자르고, 탭하면 원문을 토스트로 */
static lv_obj_t *s_dev_panel_title   = NULL;
static lv_obj_t *s_dev_list          = NULL;  /* 스크롤 컨테이너(s_log_container 대응) */
static lv_obj_t *s_dev_log_label     = NULL;
static lv_obj_t   *s_dev_log_pause_btn = NULL;
static lv_obj_t   *s_dev_log_pause_lbl = NULL;
static lv_obj_t   *s_dev_save_dd       = NULL;
static lv_obj_t   *s_dev_tag_dd        = NULL;
static lv_obj_t   *s_dev_lvl_cb[DEV_LOG_LVL_D + 1];  /* 레벨 번호로 인덱스(1~4) */
static lv_timer_t *s_dev_panel_timer   = NULL;
static uint32_t    s_dev_log_last_seq  = UINT32_MAX;
#define LOG_VIEW_CAP 6144
static char *s_dev_log_full = NULL;   /* 원문(탭 토스트용) — 화면 줄과 1:1 */
static char *s_dev_log_disp = NULL;   /* 폭에 맞춰 자른 것(화면) */
static char *s_log_full = NULL;       /* 일반 로그 원문 — 같은 구조 */
static char *s_log_disp = NULL;

/* 2026-09-08(재설계 — 단일화면+전체화면 팝업) — 로그는 설정 팝업 안에 중첩됨(별도 팝업
 * 아님). s_log_tab_built는 지금 설정 팝업의 콘텐츠 영역(s_option_content)에 로그 내용이
 * 지어져 있는지 플래그(= s_option_showing_log와 사실상 동기화됨) */
static bool        s_log_tab_built = false;
static lv_timer_t *s_log_box_timer   = NULL;  /* refresh_log_box, 예전엔 핸들 없이 생성만 하고 버림 */
static bool        s_dev_log_paused      = false;

/* 통계탭(2026-09-06, 사용자 설계) — 실제 시계열 통계 판넬. 그래프는 다음 단계, 이번엔
 * 항목별 최대/최소(peak_label)와 페이지네이션된 값 테이블(stats_table)만 구현.
 * peak_title/prev_lbl/next_lbl은 정적 제목이라 refresh_lang_texts에서 갱신 —
 * peak_label/table/page_label 내용은 refresh_stats_page() 타이머가 매번 새로 채움 */
static lv_obj_t *s_stats_table       = NULL;
static lv_obj_t *s_stats_table_header_lbl = NULL;  /* 2026-09-07 버그수정 — refresh_lang_texts에서 갱신하려면 전역이어야 함 */
static lv_obj_t *s_stats_page_label  = NULL;
static lv_obj_t *s_stats_prev_btn    = NULL;
static lv_obj_t *s_stats_prev_lbl    = NULL;
static lv_obj_t *s_stats_next_btn    = NULL;
static lv_obj_t *s_stats_next_lbl    = NULL;
static lv_obj_t *s_stats_jump_prev_btn = NULL;
static lv_obj_t *s_stats_jump_prev_lbl = NULL;
static lv_obj_t *s_stats_jump_next_btn = NULL;
static lv_obj_t *s_stats_jump_next_lbl = NULL;
static uint32_t  s_stats_page_index  = 0;  /* 0 = 가장 최근 페이지 */
#define STATS_JUMP_PAGE_COUNT 10

/* 2026-09-07(통계탭 레이아웃 재설계, 사용자 설계 — "개괄" 판넬) — 구 "최대/최소 판넬"
 * 대체. 제목+Scale은 좌우 서브판넬 바깥(전체폭), 서브판넬은 좌=온도/이산화탄소,
 * 우=습도/암모니아. Scale을 바꾸면 이 판넬 숫자도 그 기간 기준으로 재계산됨(사용자 확정) */
static lv_obj_t *s_stats_overview_title = NULL;
static lv_obj_t *s_stats_scale_dd       = NULL;
/* 2026-09-15(사용자 지시 — "Air T, Air H, Agar T는 역상으로(누를 수 있다는 표시)... 콜론
 * 까지만") — 탭 가능한 3줄(온도/습도/Agar)만 라벨을 badge(콜론까지, 역상)+value(숫자,
 * 보통 스타일) 두 위젯으로 쪼갬. CO2/암모니아는 탭 불가라 기존처럼 라벨 하나 그대로 */
static lv_obj_t *s_overview_temp_badge  = NULL;
static lv_obj_t *s_overview_temp_value  = NULL;
static lv_obj_t *s_overview_humi_badge  = NULL;
static lv_obj_t *s_overview_humi_value  = NULL;
static lv_obj_t *s_overview_agar_value  = NULL;   /* 2026-11-14 — 배지 평균만, 탭 없음(CO2처럼 라벨 하나) */
static lv_obj_t *s_overview_agar_pad    = NULL;   /* 오른쪽 열 빈칸(Agar 줄 높이) */
static lv_obj_t *s_overview_co2_label   = NULL;
static lv_obj_t *s_overview_nh3_label   = NULL;
/* 2026-09-15(사용자 설계 — "Air Temperature... 탭해서 토글") — 탭할 때마다 뒤집힘, 시작값은
 * "더 나은 데이터를 기본으로" 정밀(SHT45)로 둠 */
static bool s_overview_air_temp_precise = true;
static bool s_overview_air_humi_precise = true;
/* 2026-09-11(그래프 재설계) — stats_store.h의 STATS_SCALE_SECONDS가 정본(스케일별 사전집계
 * 저장 버킷폭도 이 값을 기준으로 계산되므로) — 예전엔 이 파일에 따로 복제해서 들고 있었음 */

/* 2026-09-15(사용자 설계 — "통계 팝업 구조를 완전히 바꿔야겠는데... 지금의 테이블과
 * 그래프 오가는 걸 없애고, Overview = graph 한 덩어리고... 상단바에서 기록(Record)
 * 단추를 누르면 현재의 테이블이 전화면 팝업으로") — 표<->그래프 스와이프 페이저 제거.
 * 표는 별도 Record 팝업(build_record_tab)으로 분리, 그래프는 통계 팝업에 항상 보임 */
static lv_obj_t *s_stats_graph_view  = NULL;
static lv_obj_t *s_stats_record_btn  = NULL;  /* 통계 팝업 제목바 — Record 팝업 여는 버튼 */
static lv_obj_t *s_record_popup       = NULL;
static lv_obj_t *s_record_popup_title = NULL;
static bool      s_record_tab_built   = false;
static lv_obj_t *s_stats_delete_btn  = NULL;  /* 이제 Record 팝업 제목바 소속 */
static lv_obj_t *s_stats_delete_lbl  = NULL;

/* 2026-09-10(사용자 설계 — "라인+도트", "계열 4개 선택 표시", "탭하면 값", "청록/빨강/파랑/
 * 까망") — 그래프 실제 구현. 계열 순서 고정: 0=온도(빨강) 1=습도(파랑) 2=CO2(까망)
 * 3=암모니아(짙은 노랑 — 2026-09-10 사용자 지시로 청록에서 변경). 계열마다 실제 단위/범위가
 * 달라서(온도 vs CO2 등) 화면엔 각 계열을 자기 자신의 기간 내 최소~최대 기준으로 0~100
 * 정규화해서 그리고, 탭하면 정규화 전 실제 값을 보여줌(s_stats_chart_real_values에 원본 보관) */
#define STATS_GRAPH_POINT_COUNT   STATS_AGG_POINTS_PER_SCALE  /* stats_store.h가 정본(60) */
#define STATS_TAP_MAX_DX          60   /* 탭 x와 실측 칸의 최대 거리(px) — 넘으면 표시 안 함(CO2 10분 간격 1시간 창 = 칸 10개 약 120 px의 절반) */
#define STATS_GRAPH_SERIES_COUNT  6   /* 2026-11-14(사용자 설계 — 배지보드 2대) — 공기 T·H + 배지 4, 다음 단계 보기도 최대 6 */
/* 2026-09-15(사용자 설계 — 그래프 결측/추세선 대화) — 국소 회귀에 쓸 최근접 실측 버킷
 * 개수. 실기 실측(회귀 계산은 전체~400ms 사이클 중 계열당 ~2ms, 약 2% 수준으로 무시할
 * 만함 확인) 후 사용자 확정: "5점으로 확정하자" */
#define STATS_GRAPH_REGR_N        5
/* 이 슬롯의 가장 가까운 실측값까지 거리(슬롯 단위)가 이보다 크면 "근거 부족" — 겹침
 * 차트(s_stats_gap_chart)를 점선 스타일 선으로 표시(LV_PART_ITEMS의 line_dash_width/gap,
 * lv_chart.c가 이 스타일을 그대로 벡터 드로잉에 반영함 확인) */
#define STATS_GRAPH_LOW_SUPPORT_SLOTS 3   /* 측정 주기를 모를 때(자리에 보드가 없음)만 씀 */
/* 2026-10-28(사용자 지적 — "실제 데이터가 없는 경우만 점선") — 측정 주기를 아는 계열은 빈 구간이 주기의 이 배수를 넘을 때만 점선
 * (측정이 빠짐). 실제 간격은 설정 주기보다 조금 김(SCD41 600초 설정 → 약 685초) */
#define STATS_GRAPH_MISSING_FACTOR    2
/* 2026-10-28(사용자 선택 — 길이로 잰 점선) — LVGL은 수평·수직 선만 점선 스타일로 그리고 기운 선은 실선으로 그림. 그래서 점선
 * 차트의 선은 숨기고(line_opa 0) 그리기 이벤트(cb_stats_gap_draw)에서 칸 사이 선을 따라 길이로 잰 점선(그림 ON, 빈틈 OFF px)을
 * 직접 그림 — 기울기와 상관없이 고른 점선 */
#define STATS_GRAPH_DASH_ON_PX        6
#define STATS_GRAPH_DASH_OFF_PX       4
/* 2026-10-28(사용자 지시 — 최대·최소가 그래프 위아래 끝에 닿지 않게 2px씩 여유) — 계열 값은 0~STATS_GRAPH_NORM_MAX로 정규화하고,
 * 차트 축은 위아래로 STATS_GRAPH_EDGE_PX만큼 늘린 범위(s_stats_axis_margin, 차트 높이에서 계산). 정밀도 때문에 0~100에서 0~1000으로 */
#define STATS_GRAPH_NORM_MAX          1000
#define STATS_GRAPH_EDGE_PX           2
static lv_obj_t          *s_stats_chart               = NULL;  /* 실데이터 — 선만(점마커 숨김) */
static lv_obj_t          *s_stats_gap_chart           = NULL;  /* 2026-09-11(그래프 재설계) —
    * "값이 없는 슬롯마다 그 자리에 계열 고정높이로 점만" — s_stats_chart의 자식으로 만들어
    * 똑같은 크기/위치로 겹쳐그림(부모 위에 자식이 그려지는 LVGL 기본 순서 이용), 점마커만
    * 보이고 선은 숨김. CLICKABLE을 꺼서 탭이 밑의 실데이터 차트로 그대로 전달되게 함 */
static lv_chart_series_t *s_stats_chart_series[STATS_GRAPH_SERIES_COUNT];
static lv_chart_series_t *s_stats_gap_series[STATS_GRAPH_SERIES_COUNT];
static bool               s_stats_gap_hidden[STATS_GRAPH_SERIES_COUNT];   /* 2026-10-28 — cb_stats_gap_draw용(lv_chart_hide_series와 같이) */
static lv_obj_t          *s_stats_chart_tap_label      = NULL;
static int                 s_stats_chart_tap_shown_series = -1;  /* 지금 탭 박스에 표시 중인 계열, -1=없음 */
static float               s_stats_chart_real_values[STATS_GRAPH_SERIES_COUNT][STATS_GRAPH_POINT_COUNT];
static bool                 s_stats_chart_has_value[STATS_GRAPH_SERIES_COUNT][STATS_GRAPH_POINT_COUNT];
static uint32_t             s_stats_chart_shown_points  = 0;  /* 이번에 실제로 그려진 포인트 수(<=STATS_GRAPH_POINT_COUNT) */
/* 2026-09-11(그래프 재설계 — "값 없는 슬롯은 계열 고정높이로 점만") — 정규화축(0~100) 기준
 * 온도7/10·습도6/10·이산화탄소5/10·암모니아4/10, chan_types 배열과 동일 순서 */
static const int32_t s_stats_gap_ref_height[STATS_GRAPH_SERIES_COUNT] = {
    STATS_GRAPH_NORM_MAX * 7 / 10, STATS_GRAPH_NORM_MAX * 6 / 10, STATS_GRAPH_NORM_MAX * 5 / 10, STATS_GRAPH_NORM_MAX * 4 / 10,
    STATS_GRAPH_NORM_MAX * 3 / 10, STATS_GRAPH_NORM_MAX * 2 / 10 };
static int32_t s_stats_axis_margin = 0;  /* 2026-10-28 — 축 위아래 여유(정규화 단위), refresh_stats_graph에서 차트 높이로 계산 */
/* 2026-09-11(사용자 지적 — "내가 원한건 그래프 상단에 4계열의 최대값, 하단에 4계열의
 * 최소값을 표시하는 거야") — 정규화가 계열별 자기 min~max를 0~100에 매핑하므로, 각 계열의
 * 실제 최대값은 그 계열 선이 차트 "맨 위"에 닿는 지점, 최소값은 "맨 아래"에 닿는 지점과
 * 항상 일치함 — 그래서 4계열 최대값을 차트 상단에 한 줄로, 4계열 최소값을 하단에 한 줄로 */
static lv_obj_t          *s_stats_graph_max_row       = NULL;
static lv_obj_t          *s_stats_graph_min_row       = NULL;
static lv_obj_t          *s_stats_graph_max_label[STATS_GRAPH_SERIES_COUNT];
static lv_obj_t          *s_stats_graph_min_label[STATS_GRAPH_SERIES_COUNT];
/* 2026-09-15(사용자 설계 — "온습도/Agar/가스 이렇게 세가지로 나눠서 선택") — 그래프 상단의
 * 그룹 선택 3버튼(온습도/Agar/가스) */
static lv_obj_t          *s_stats_cat_btn[3];    /* 2026-11-14(사용자 설계) — 1단: T/H, Gas, Basic */
static lv_obj_t          *s_stats_mode_btn[2];   /* Kind, Device */
static lv_obj_t          *s_stats_page_btn[4];   /* AirT·AirH·AgarT 또는 보드 별명(STATS_PAGE_BTNS) */
static lv_obj_t          *s_stats_seg[3];        /* 1단 단계별 덩어리(세그먼트) */
static lv_obj_t          *s_stats_leg_item[6];   /* 2단 legend(STATS_GRAPH_SERIES_COUNT): 칸, 색 네모, 이름 */
static lv_obj_t          *s_stats_leg_sw[6];
static lv_obj_t          *s_stats_leg_lbl[6];
/* 2026-09-15(사용자 지적 — "체크박스를 탭하면 끄고, 체크박스 글씨를 탭하면 정밀/기본이
 * 바껴야... 바의 공간이 모자라") — 스왑 버튼을 따로 두면 줄 공간이 부족해서, 체크박스
 * 하나로 통합: 인디케이터(네모) 탭=표시/숨김, 글씨 탭=정밀/간이 전환(cb_stats_chart_
 * series_toggle에서 탭 x좌표로 구분) — 별도 위젯 불필요해서 제거함 */
/* 2026-09-11(그래프 재설계 항목4/6) — 스와이프로 과거로 넘어간 칸 수(0=지금). 매 갱신마다
 * "지금"을 다시 계산해서 이 오프셋 기준으로 창을 다시 잡음(사용자 지시: "갱신이 되면,
 * 다시 12시간 전 창을 보여줘야 한다") — 절대시각을 저장하지 않음 */
static int                  s_stats_graph_offset = 0;
static bool                  s_stats_graph_force_refresh = false;  /* 스와이프 직후 즉시 반영용 */
/* 2026-09-15(사용자 지시 — "SD 읽기, 회귀 계산, 그리기 완료 이 3가지로 나누어 로그로 측정")
 * — 3/3: 실제 픽셀 그리기 완료. lv_chart_set_series_values() 직후 타임스탬프를 찍어두고,
 * LV_EVENT_REFR_READY(디스플레이 전체 리프레시가 실제 flush까지 끝난 시점, lv_refr.c 확인)
 * 콜백에서 그 차이를 로그 — 이게 "실제 그리기 시간"의 정의 */
static volatile bool         s_stats_draw_pending    = false;
static volatile int64_t      s_stats_draw_request_us = 0;

static void cb_stats_draw_refr_ready(lv_event_t *e)
{
    (void)e;
    if (!s_stats_draw_pending) return;
    s_stats_draw_pending = false;
    int64_t now_us = esp_timer_get_time();
    ESP_LOGD(TAG, "STATSGRAPH draw done: %lldus", (long long)(now_us - s_stats_draw_request_us));
}
/* 2026-09-11(사용자 지시 — "기기 반응이 느린 편... 스와이프 인식됨을 알려야") — 제스처
 * 인식 즉시(느릴 수 있는 실제 갱신 전에) 잠깐 보여주는 방향 힌트 */
static lv_obj_t          *s_stats_graph_swipe_hint     = NULL;
/* 2026-09-11(그래프 재설계 항목5) — 스케일별 X축 표기 간격(초). "1H: 10분, 12H: 1H, 1D: 2H,
 * 3D: 12H, 1W: 1D 간격으로 표기해"(사용자 지시) — STATS_SCALE_SECONDS와 동일 순서 */
static const uint32_t s_stats_xaxis_interval_sec[STATS_SCALE_COUNT] = { 600, 3600, 7200, 43200, 86400 };
#define STATS_GRAPH_X_LABEL_MAX 13  /* 1D 스케일이 2H간격=12칸+1=13개로 가장 많음 */
static lv_obj_t          *s_stats_graph_xaxis_row      = NULL;
static lv_obj_t          *s_stats_graph_x_labels[STATS_GRAPH_X_LABEL_MAX];

/* 2026-09-08(재설계 — 단일화면+전체화면 팝업) — 통계는 상단바 버튼이 여는 전체화면 팝업.
 * s_stats_popup은 create_page_popup()이 만든 오버레이 루트(열려있을 때만 존재),
 * s_stats_tab_built는 지금 내용이 지어져 있는지 — refresh_lang_texts()가 이 플래그로
 * 건드릴지 판단(변수명은 구 탭 버전에서 그대로 재사용, 의미는 "팝업 열림"으로 바뀜) */
static lv_obj_t   *s_stats_popup       = NULL;
static lv_obj_t   *s_stats_popup_title = NULL;
static bool        s_stats_tab_built = false;
static lv_timer_t *s_stats_page_timer  = NULL;

/* 2026-09-08(카메라 팝업 추출) — 카메라는 통계/설정과 달리 콘텐츠를 새로 짓지 않고
 * 기존 toolbar(s_camera_content)/split_row(s_camera_split_row)를 이 팝업으로 재부모화만
 * 함 — 그 둘의 내부 위젯(드롭다운/목록/미리보기)에 걸린 기존 이벤트/타이머는 그대로 살아있어
 * 손댈 필요 없음 */
static lv_obj_t   *s_camera_popup       = NULL;
static lv_obj_t   *s_camera_popup_title = NULL;
/* 2026-09-28(사용자 지시) — 팝업 안내 문구: 열자마자 "불러오는 중", 첫 갱신 틱(SD 이력 카메라 스캔) 뒤 카메라가
 * 있으면 숨기고 없으면 "카메라도 사진도 아직 없음"으로 바꿈. 팝업의 자식이라 팝업을 지우면 같이 지워짐 */
static lv_obj_t   *s_camera_popup_msg   = NULL;

/* 2026-09-08(사용자 설계 — 연결 기능 주화면 이관) — 연결된 장치 행을 탭하면 뜨는 개별설정
 * 팝업(Alias 편집 + [센서일 때만]측정주기 편집 + 연결끊기). s_device_popup_node는 static
 * 싱글턴 하나뿐(모달은 한 번에 하나만 뜨는 이 앱의 기존 관례와 동일 — show_confirm_popup의
 * ctx가 "Yes" 탭 시점까지 살아있어야 해서 스택 임시변수 대신 static 사용) */
static lv_obj_t          *s_device_popup       = NULL;
static lv_obj_t          *s_device_popup_title = NULL;
static lv_obj_t          *s_device_alias_ta    = NULL;
static lv_obj_t          *s_device_keyboard    = NULL;
static lv_obj_t          *s_device_disconnect_btn = NULL;  /* 2026-09-08 — 웹 인젝션(ui_main_inject_disconnect)용 핸들 */
/* 2026-09-09(사용자 설계 — "Alias도 Apply 버튼 넣고, 눌렀을 때만 적용, 안 누르고 닫으면
 * 적용 안 되게") — 측정주기/촬영주기와 동일한 [값][Apply] 패턴. applied_text는 "마지막으로
 * 저장(Apply)된 값" — 지금 입력창 텍스트와 다를 때만 Apply 버튼 활성화 */
static lv_obj_t          *s_device_alias_apply_btn = NULL;
static char               s_device_alias_applied_text[DEVICE_CONFIG_ALIAS_MAX_LEN];
static bool                s_device_popup_is_sensor = false;
static node_hub_node_t  s_device_popup_node;

/* 2026-09-16(SR/Power Control, 순수 대화로 재설계 — "공학 관점에선 좋은데 사용자 관점에선
 * 쓰기 힘들다") — 문장형 골격("(채널)가 (오르면/내리면) (켜/꺼)라") + AI On/Off 토글.
 * AI On이면 아래 상세 항목(Based on/통계/추세/최소유지)은 화면에서 아예 숨기고 스마트
 * 기본값으로 채움 — 서로 의존적인 필드가 많아 필드별 개별 Apply 대신 버튼 하나로 일괄 저장 */
static lv_obj_t  *s_relay_popup       = NULL;
static lv_obj_t  *s_relay_popup_title = NULL;
static lv_obj_t  *s_relay_keyboard    = NULL;
static int        s_relay_popup_idx  = -1;

/* 2026-09-17(사용자 지적 — "변수(모델)와 그 값을 반영(콘트롤)하는 코드로 만들었어야지",
 * "디폴트 값이 있고, 사용자가 지정 안하면 디폴트 값이 모델에 적용되고, 콘트롤에 의해서 모델
 * 값이 바뀌면 저장하고 다시 뷰가 반영하게") — 이전엔 Apply 시점에 위젯들을 여기저기서 직접
 * 읽어 저장했고, "값이 바뀌었나"도 "VALUE_CHANGED 이벤트가 뜨었나"로만 판단했음. 그런데
 * 드랍다운 기본 선택값이 이미 사용자가 고르려는 값과 같으면(정준화 버그로 엉뚱한 기본값이
 * 뜬 경우 등) VALUE_CHANGED가 애초에 안 뜨고, Apply 버튼은 DISABLED 상태를 유지 —
 * LV_STATE_DISABLED면 LVGL 인풋 드라이버가 클릭 이벤트 자체를 안 만들어서(lv_indev.c
 * is_enabled 체크) 탭이 조용히 씹힘. 실제 값이 저장 안 되는 버그의 근본원인이었음. 모델
 * (s_relay_form)을 두고, 모든 콘트롤 변경이 relay_sync_form_from_widgets()로 모델을 다시
 * 채운 뒤 스냅샷(s_relay_popup_snapshot, 팝업 연 시점 값)과 실제 내용을 비교해서 dirty를
 * 판단하도록 바꿈 — "이벤트가 떴는가"가 아니라 "값이 실제로 다른가"로 판정 */
static power_relay_config_t s_relay_form;
static power_relay_config_t s_relay_popup_snapshot;
/* 2026-10-09 — 릴레이 타이머(할 일 AG): 팝업이 고친 값과 연 시점 값(모델-뷰-dirty, 설정과 같은 방식) */
static power_relay_timer_t s_relay_timer_form;
static power_relay_timer_t s_relay_timer_snapshot;
static lv_obj_t *s_relay_act_item_row = NULL, *s_relay_item_group = NULL, *s_relay_sentence_row = NULL, *s_relay_timer_box = NULL;
/* 2026-10-09(사용자 설계) — 맨 위 줄: 왼쪽 강제 스위치, 오른쪽 방식 드롭다운(0 타이머 / 1 센서 AI / 2 센서 수동).
 * 강제가 켜져 있으면 방식·판넬은 비활성, 꺼져 있을 때만 방식대로. 방식은 저장값 둘에 대응(timer_mode, ai_mode) */
static lv_obj_t *s_relay_mode_dd = NULL;
/* 2026-10-09(사용자 설계 확정) — 방식 하나로: 강제 / 타이머 / 센서 AI / 센서 수동. 방식·값을 바꾸면 맨 위 줄 적용 버튼으로만
 * 반영(릴레이는 외부 기기라 명시적 적용 — 강제도 경고 창 없이 같은 규칙), 적용 없이 닫으면 모두 버림 */
/* 2026-11-12(사용자 설계 — 상태 = 설정됨/미설정, 강제는 상태 위에 얹힘) — 방식에서 강제를 빼고 미설정을 넣음. 강제는 팝업 맨 위
 * 따로(강제: 해제/켬/끔 + 자동 해제), 아래 방식은 강제가 풀렸을 때 돌아갈 상태. 반영은 여전히 적용 버튼 하나(10-09 규칙) */
enum { RELAY_MODE_UNSET = 0, RELAY_MODE_TIMER = 1, RELAY_MODE_SENSOR_AI = 2, RELAY_MODE_SENSOR_MANUAL = 3 };
static lv_obj_t *s_relay_override_box = NULL, *s_relay_ovr_dd = NULL, *s_relay_ovr_rel_dd = NULL;
static int relay_mode_sel(void) { return s_relay_mode_dd ? (int)lv_dropdown_get_selected(s_relay_mode_dd) : RELAY_MODE_SENSOR_AI; }
static bool relay_mode_is_sensor(int m) { return m == RELAY_MODE_SENSOR_AI || m == RELAY_MODE_SENSOR_MANUAL; }
/* 강제 드롭다운: 0 해제 / 1 켬 / 2 끔(STR_OPT_OVERRIDE_LIST 순서) */
static int relay_ovr_sel(void) { return s_relay_ovr_dd ? (int)lv_dropdown_get_selected(s_relay_ovr_dd) : 0; }
/* 2026-11-12(사용자 결정 2-2) — 센서 조건을 한 번도 입력한 적 없는 릴레이(configured 아님)는 채널을 고르기 전까지 채널 칸에
 * "선택"만 보이고 값 칸은 비움, 적용도 안 됨(기본값이 설정처럼 보이지 않게). 채널을 고르면 그 채널 기본값을 채움 */
static bool s_relay_chan_chosen = true;
static lv_obj_t *s_rt_on_name = NULL, *s_rt_off_name = NULL, *s_rt_on_lbl = NULL, *s_rt_off_lbl = NULL;
static lv_obj_t *s_rt_dn_switch = NULL, *s_rt_dn_box = NULL;
static lv_obj_t *s_rt_daystart_lbl = NULL, *s_rt_nightstart_lbl = NULL, *s_rt_non_lbl = NULL, *s_rt_noff_lbl = NULL;
static const uint32_t s_manual_release_values[] = { 0, 600, 1800, 3600, 10800 };   /* STR_OPT_MANUAL_RELEASE_LIST 순서 */

/* 시간 길이 표시: 1시간30분, 15분, 45초(영어 1h30m 식). 0이면 "0" + 초 단위 */
static void fmt_duration(char *buf, size_t cap, uint32_t sec)
{
    const char *u = ui_str(STR_DUR_UNITS);
    char uh[16] = "", um[16] = "", us[16] = "";
    const char *p1 = strchr(u, '\n'), *p2 = p1 ? strchr(p1 + 1, '\n') : NULL;
    if (p1 && p2) {
        snprintf(uh, sizeof(uh), "%.*s", (int)(p1 - u), u);
        snprintf(um, sizeof(um), "%.*s", (int)(p2 - p1 - 1), p1 + 1);
        snprintf(us, sizeof(us), "%s", p2 + 1);
    }
    uint32_t h = sec / 3600, m = (sec / 60) % 60, s = sec % 60;
    size_t n = 0;
    buf[0] = '\0';
    if (h) n += (size_t)snprintf(buf + n, cap > n ? cap - n : 0, "%u%s", (unsigned)h, uh);
    if (m && n < cap) n += (size_t)snprintf(buf + n, cap - n, "%u%s", (unsigned)m, um);
    if ((s || (!h && !m)) && n < cap) snprintf(buf + n, cap - n, "%u%s", (unsigned)s, us);
}

static void fmt_clock_min(char *buf, size_t cap, uint16_t min)
{
    snprintf(buf, cap, "%02u:%02u", (unsigned)(min / 60) % 24, (unsigned)(min % 60));
}

/* 릴레이 행 요약(타이머) — 틀의 {on}{off}{non}{noff}를 채움 */
static void fill_timer_summary(char *out, size_t cap, const power_relay_timer_t *t)
{
    char on[24], off[24], non[24], noff[24];
    fmt_duration(on, sizeof(on), t->on_sec);
    fmt_duration(off, sizeof(off), t->off_sec);
    fmt_duration(non, sizeof(non), t->night_on_sec);
    fmt_duration(noff, sizeof(noff), t->night_off_sec);
    const char *tp = ui_str(t->day_night ? STR_FMT_RELAY_TIMER_DN_SUMMARY : STR_FMT_RELAY_TIMER_SUMMARY);
    size_t n = 0;
    out[0] = '\0';
    while (*tp && n + 1 < cap) {
        const char *rep = NULL; size_t skip = 0;
        if (strncmp(tp, "{noff}", 6) == 0) { rep = noff; skip = 6; }
        else if (strncmp(tp, "{non}", 5) == 0) { rep = non; skip = 5; }
        else if (strncmp(tp, "{off}", 5) == 0) { rep = off; skip = 5; }
        else if (strncmp(tp, "{on}", 4) == 0) { rep = on; skip = 4; }
        if (rep) {
            int w = snprintf(out + n, cap - n, "%s", rep);
            if (w < 0) break;
            n += (size_t)w;
            if (n >= cap) { n = cap - 1; break; }
            tp += skip;
        } else {
            out[n++] = *tp++;
        }
    }
    out[n] = '\0';
}

static lv_obj_t  *s_relay_alias_ta         = NULL;
static lv_obj_t  *s_relay_alias_apply_btn  = NULL;
static char       s_relay_alias_applied_text[POWER_RELAY_ALIAS_MAX_LEN];

static lv_obj_t  *s_relay_ai_switch       = NULL;

/* 2026-09-17(사용자 재작성) — 밝은 회색 판넬 하나에 Apply 대상 전체(문장골격~최소유지)를
 * 담고, Apply는 그 판넬 우측 상단 */
static lv_obj_t  *s_relay_gray_panel       = NULL;

/* 문장형 골격: "Turn (On/Off) if (채널) (도달/미만) [값] +/- [오차] [단위]" */
static lv_obj_t  *s_relay_action_word_dd    = NULL;  /* 켜짐/꺼짐 */
static lv_obj_t  *s_relay_chan_dd          = NULL;
static lv_obj_t  *s_relay_direction_word_dd = NULL;  /* 도달/미만 */
static lv_obj_t  *s_relay_value_lbl        = NULL;   /* 탭하면 롤러 팝업(기준값) */
static lv_obj_t  *s_relay_margin_lbl       = NULL;   /* 탭하면 롤러 팝업(오차) */
static lv_obj_t  *s_relay_unit_lbl         = NULL;   /* 채널에 따라 단위 텍스트만 갱신 */
static float      s_relay_center_value     = 0.0f;
static float      s_relay_margin_value     = 0.0f;

/* AI Off일 때만 보이는 상세 묶음 — Based on/그룹선택/장치선택/통계를 한 줄에(2026-09-17) */
static lv_obj_t  *s_relay_advanced_box    = NULL;
static lv_obj_t  *s_relay_basedon_dd      = NULL;   /* Group/Device */
static lv_obj_t  *s_relay_group_choice_dd  = NULL;  /* Air T(Basic)/Air T(Fine)/Agar — Based on==Group && 채널==온도일 때만 */
static lv_obj_t  *s_relay_device_dd       = NULL;   /* Based on==Device일 때만 */
static uint8_t    s_relay_device_dd_macs[NODE_HUB_MAX_NODES][6];
static int        s_relay_device_dd_count = 0;
static lv_obj_t  *s_relay_source_stat_dd  = NULL;   /* Max/Min/Avg — Group/Device 공통, 라벨 없음 */
static lv_obj_t  *s_relay_trend_switch       = NULL;
static lv_obj_t  *s_relay_trend_window_dd    = NULL;  /* 2026-09-18: 텍스트입력 -> 드랍다운 */
static lv_obj_t  *s_relay_min_hold_dd        = NULL;  /* 2026-09-18: 텍스트입력 -> 드랍다운 */
static lv_obj_t  *s_relay_apply_btn          = NULL;
static lv_obj_t  *s_relay_apply_lbl          = NULL;

/* 값 하나를 고르는 공용 롤러 팝업(Center/Margin이 씀) */
static lv_obj_t  *s_value_roller            = NULL;
/* 2026-09-17(사용자 설계 — "폰처럼 반응이 빠르지 않아서... 온도는 2개(정수, 소수)로") —
 * 소수 있는 채널(온도/습도)은 정수부+소수 첫째자리 롤러 2개로 나눔. NULL이면 단일 롤러 모드
 * (CO2 등 정수 채널) */
static lv_obj_t  *s_value_roller2           = NULL;
/* CO2: 천/백/십의 자리 3-롤러(2026-09-17 사용자 설계 — "롤러 3개 + 0 ppm") — roller3가
 * non-NULL이면 3-롤러(CO2) 모드, roller2만 있으면 2-롤러(온도/습도) 모드 */
static lv_obj_t  *s_value_roller3           = NULL;
static int        s_value_roller_r1_min     = 0;  /* 롤러1(정수부)의 0번 인덱스가 나타내는 값 */
static lv_obj_t  *s_value_roller_target_lbl = NULL;
static float     *s_value_roller_target_var = NULL;
static float      s_value_roller_min        = 0.0f;
/* 2026-09-18 — CO2 3-롤러(천/백/십의 자리)는 각 자리가 독립이라 조합 결과가 spec.min_v
 * (예: 400)보다 작아질 수 있음(예: 0-0-0 = 0). 확정 시 이 범위로 clamp */
static float      s_value_roller_max        = 0.0f;
static float      s_value_roller_step       = 1.0f;
static int        s_value_roller_decimals   = 0;


/* 설정탭 카메라 리스트/상황판 1초 갱신 타이머 — 팝업/뷰어가 떠 있는 동안은 일시정지
 * (모달 위에서 터치하는 도중에 뒤에서 리스트를 지우고 다시 그리면 터치 처리와 간섭해서
 * 반응이 느려지거나 아예 안 먹는 문제가 있었음, 실기로 확인) */
static lv_timer_t *s_camera_list_timer = NULL;
static lv_timer_t *s_sensor_list_timer = NULL;

/* 2026-09-08(재설계) — 설정은 상단바 버튼이 여는 전체화면 팝업. s_option_popup은 오버레이
 * 루트, s_option_content는 헤더 아래 실제 위젯이 지어지는 컨테이너(설정<->로그 콘텐츠
 * 바꿔치기가 이 안에서 일어남), s_option_popup_title은 헤더 제목(설정/로그 전환 시 텍스트만
 * 바뀜), s_option_showing_log는 지금 콘텐츠가 로그인지 설정인지 */
static lv_obj_t *s_option_popup       = NULL;
static lv_obj_t *s_option_content     = NULL;
static lv_obj_t *s_option_popup_title = NULL;
static bool      s_option_tab_built = false;  /* 설정 팝업이 열려있는지(설정/로그 어느 쪽이든) */
static lv_timer_t *s_dashboard_timer   = NULL;

/* 2026-09-07 — s_camera_list_timer/s_sensor_list_timer는 이제 설정탭 팝업이 열려있을
 * 때만 존재함(popup 수명과 같이 감). 팝업이 닫혀있는 동안 다른 모달(예: 상황판에서 뜨는
 * 확인팝업)이 이 함수를 불러도 NULL 타이머를 건드리지 않도록 방어 — lv_timer_pause/resume은
 * NULL을 안전하게 처리 안 함(lv_timer.c 확인) */
static void pause_bg_timers(void)
{
    if (s_camera_list_timer) lv_timer_pause(s_camera_list_timer);
    if (s_sensor_list_timer) lv_timer_pause(s_sensor_list_timer);
    lv_timer_pause(s_dashboard_timer);
}

static void resume_bg_timers(void)
{
    if (s_camera_list_timer) lv_timer_resume(s_camera_list_timer);
    if (s_sensor_list_timer) lv_timer_resume(s_sensor_list_timer);
    lv_timer_resume(s_dashboard_timer);
}

/* ════════════════════════════════════════════════════════════
 * 토스트 + 로고 경고 아이콘 — 메모리/통신 실패를 로그(통계 탭)에만 남기지 않고
 * 화면에 바로 보여주기 위함(2026-08-01, 사용자 지시: "네 코드가 에러처리가 없어서
 * 지금까지 헤멘거잖아"). ui_log_add_err()/ui_log_add_warn()으로 남긴 게 있으면 200ms
 * 폴링 타이머가 잡아서 토스트로 띄우고, 로고를 경고 아이콘으로 바꿈.
 * 2026-08-11, 사용자 지시로 에러/워닝 색 분리(빨강/노랑) — bg_color를 매개변수로 받게
 * 일반화(예전 show_error_toast, 이름도 변경)
 * ════════════════════════════════════════════════════════════ */
static void show_toast(const char *msg, lv_color_t bg_color)
{
    if (s_toast) {
        lv_obj_delete(s_toast);
        s_toast = NULL;
    }
    s_toast = lv_obj_create(lv_screen_active());
    lv_obj_set_size(s_toast, LV_PCT(85), LV_SIZE_CONTENT);
    lv_obj_align(s_toast, LV_ALIGN_TOP_MID, 0, 85);  /* tab bar(75px) 바로 아래 */
    lv_obj_set_style_bg_color(s_toast, bg_color, 0);
    lv_obj_set_style_bg_opa(s_toast, LV_OPA_COVER, 0);  /* 2026-09-07(사용자 지시) — 모든 팝업류 완전 불투명 */
    lv_obj_set_style_pad_all(s_toast, 10, 0);

    lv_obj_t *lbl = lv_label_create(s_toast);
    lv_label_set_text(lbl, msg);
    lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(lbl, LV_PCT(100));
    lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(lbl, lv_color_white(), 0);

    s_toast_expire_ms = lv_tick_get() + 4000;
}

/* 2026-09-08(사용자 재설계 — 3단계 상태 아이콘) — s_error_active/s_warn_active가 바뀔 때마다
 * 호출, 정상/경고/에러 3개 중 하나만 보이게 함. 에러가 하나라도 있으면 항상 에러 표시가
 * 우선(둘 다 활성이어도) — 기존 이진 로직(2026-08-11)의 우선순위 그대로 유지 */
static void update_logo_warning_display(void)
{
    if (!s_status_normal || !s_status_warning || !s_status_error) return;
    lv_obj_add_flag(s_status_normal, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_status_warning, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_status_error, LV_OBJ_FLAG_HIDDEN);
    if (s_error_active || s_sd_io_fail_active) {
        lv_obj_remove_flag(s_status_error, LV_OBJ_FLAG_HIDDEN);
    } else if (s_warn_active) {
        lv_obj_remove_flag(s_status_warning, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_remove_flag(s_status_normal, LV_OBJ_FLAG_HIDDEN);
    }
}

/* ════════════════════════════════════════════════════════════
 * 2026-09-29(사용자 설계) — 화면 끄기: LCD 열화 방지. 백라이트(CH422G IO2)만 끄고 통신/저장/웹은 그대로.
 *  - 자동: 설정의 분(0=안 끔)만큼 터치가 없으면 끔 — 터치할 때마다 타이머를 다시 시작(이벤트 방식)
 *  - 수동: 로고 옆 아이콘
 *  - 켜기: 아무 곳이나 터치. 깨운 첫 터치는 무시(맨 위 레이어의 투명 막이 받아 삼키고 손을 떼면 사라짐)
 *  - 꺼진 동안 새 W/E가 뜨면 켬(자동 꺼짐이 켜져 있으면 그 시간 뒤 다시 꺼짐)
 * ════════════════════════════════════════════════════════════ */
static bool        s_screen_off = false;
static lv_obj_t   *s_screen_wake_overlay = NULL;
static lv_timer_t *s_screen_off_timer = NULL;

static void screen_backlight(bool on)
{
    esp_err_t err = ch422g_set_io(CH422G_IO_BACKLIGHT, on);
    sd_health_mark(SDH_MARK_SCREEN, on);   /* 2026-10-21 — SD 명령 기록에 화면 켜기/끄기 */
    if (err != ESP_OK) ESP_LOGW(TAG, "Backlight %s failed: %s", on ? "on" : "off", esp_err_to_name(err));
}

/* 자동 꺼짐 타이머를 설정값으로 다시 시작(0분이면 멈춤) */
static void screen_restart_auto_timer(void)
{
    if (!s_screen_off_timer) return;
    uint8_t min = device_config_get_screen_off_min();
    if (min == 0) {
        lv_timer_pause(s_screen_off_timer);
        return;
    }
    lv_timer_set_period(s_screen_off_timer, (uint32_t)min * 60000U);
    lv_timer_reset(s_screen_off_timer);
    lv_timer_resume(s_screen_off_timer);
}

static void screen_on(void)
{
    if (s_screen_off) {
        screen_backlight(true);
        s_screen_off = false;
        ESP_LOGI(TAG, "Screen on");
    }
    screen_restart_auto_timer();
}

static void cb_screen_wake_overlay(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_PRESSED) {
        screen_on();  /* 켜기만 — 이 터치는 막이 삼킴 */
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        if (s_screen_wake_overlay) {
            lv_obj_delete_async(s_screen_wake_overlay);
            s_screen_wake_overlay = NULL;
        }
    }
}

static void screen_off(void)
{
    if (s_screen_off) return;
    s_screen_off = true;
    if (!s_screen_wake_overlay) {
        s_screen_wake_overlay = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(s_screen_wake_overlay);
        lv_obj_set_size(s_screen_wake_overlay, LV_PCT(100), LV_PCT(100));
        lv_obj_add_flag(s_screen_wake_overlay, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(s_screen_wake_overlay, cb_screen_wake_overlay, LV_EVENT_ALL, NULL);
    }
    screen_backlight(false);
    if (s_screen_off_timer) lv_timer_pause(s_screen_off_timer);
    ESP_LOGI(TAG, "Screen off");
    web_session_local_release();
}

/* 새 W/E — 꺼져 있으면 켜고 막도 치움(이번엔 터치로 깨운 게 아니므로 다음 터치는 정상 동작) */
static void screen_wake_for_alert(void)
{
    if (!s_screen_off) return;
    if (s_screen_wake_overlay) {
        lv_obj_delete(s_screen_wake_overlay);
        s_screen_wake_overlay = NULL;
    }
    screen_on();
}

static void cb_screen_auto_off(lv_timer_t *t)
{
    (void)t;
    screen_off();
}

static void cb_screen_touch_activity(lv_event_t *e)
{
    (void)e;
    pin_touch_activity();   /* 2026-11-23 — 자동 잠금 타이머도 다시 시작 */
    if (!s_screen_off) screen_restart_auto_timer();
}

static void cb_screen_off_icon(lv_event_t *e)
{
    (void)e;
    screen_off();
}

/* 2026-10-23(사용자 설계 — SD 꺼내기: 전원을 끄거나 카드를 빼기 전에 SD 읽기·쓰기를 멈춤. 10-23 11:43 플래시 리셋이 사진 저장 도중이라 카드가 응답하지 않게 됨 — 카드를 뺐다 꽂아야 풀림) — 상단바 화면 잠금 아이콘 옆 꺼내기 아이콘. 누르면 확인 뒤 멈춤, 멈춘 상태에서 누르면 다시 마운트 */
static lv_obj_t *s_sd_eject_icon = NULL;
static lv_color_t s_sd_eject_normal_color;   /* 화면 잠금 아이콘과 같은 테마 기본 글자색(만들 때 잡음) */
static void refresh_storage_status_label(void);
static void cb_sd_eject_icon(lv_event_t *e);   /* 아래(show_alert_popup 뒤) */

static void sd_eject_icon_update(void)
{
    if (!s_sd_eject_icon) return;
    /* 10-23 — 흰색으로 두었더니 밝은 상단바에서 안 보였음(사용자) — 평소엔 테마 기본색, 꺼낸 동안만 주황 */
    lv_obj_set_style_text_color(s_sd_eject_icon, sd_storage_is_ejected() ? lv_palette_main(LV_PALETTE_ORANGE) : s_sd_eject_normal_color, 0);
}


static void cb_screen_off_changed(lv_event_t *e)
{
    (void)e;
    uint16_t idx = lv_dropdown_get_selected(s_screen_off_dd);
    uint32_t min = (idx < (sizeof(s_screen_off_values) / sizeof(s_screen_off_values[0]))) ? s_screen_off_values[idx] : 0;
    device_config_set_screen_off_min((uint8_t)min);
    screen_restart_auto_timer();
}

/* ════════════════════════════════════════════════════════════
 * 2026-10-03(할 일 AD — 사용자 결정: 웹과 콘 화면 동시 사용 없음) — 웹 접속 중 콘 잠금 화면. 맨 위 레이어(팝업들보다 위)를
 * 덮고 터치를 막음. "웹 연결 끊고 사용"을 누르면 콘이 넘겨받음(web_session_takeover — 웹엔 "콘에서 사용 중").
 * 웹이 시작한 진행 중 작업은 그대로 끝까지 감(같은 모델 함수라 결과가 콘 화면에 반영됨)
 * ════════════════════════════════════════════════════════════ */
static lv_obj_t *s_web_lock_overlay = NULL;
static lv_obj_t *s_web_lock_msg = NULL;
static lv_obj_t *s_web_lock_btn_lbl = NULL;

static void cb_web_lock_takeover(lv_event_t *e)
{
    (void)e;
    web_session_takeover();  /* 잠금 해제는 콜백(ui_main_on_web_session_lock)을 거쳐 옴 */
}

static lv_obj_t *s_error_warn_popup;                /* 정의는 에러·경고 목록 부분 */
static void cb_close_error_warn_popup(lv_event_t *e);

/* 잠금 화면을 띄울 때 — 열려 있던 설정 팝업을 닫음. 웹 잠금: 팝업은 열 때 모델을 복사해 두므로, 웹이 바꾼 뒤 넘겨받으면
 * 옛 값으로 덮어쓸 수 있음. 복원 잠금(2026-10-22): 통계 팝업의 그래프 갱신이 옮기기 잠금을 기다리며 화면을 멈춤 */
static void close_setting_popups(void)
{
    if (s_device_popup) teardown_device_popup();
    if (s_relay_popup) teardown_relay_popup();
    if (s_camera_popup) teardown_camera_tab();
    if (s_stats_popup) teardown_stats_tab();
    if (s_error_warn_popup) cb_close_error_warn_popup(NULL);
    if (s_option_popup) {  /* 설정·로그 팝업(cb_close_option_popup과 같은 정리 — 로그를 보고 있었으면 로그부터) */
        if (s_log_tab_built) teardown_log_tab();
        else teardown_option_tab();
        lv_obj_delete(s_option_popup);
        s_option_popup = NULL;
        s_option_content = NULL;
        s_option_popup_title = NULL;
        s_option_tab_built = false;
    }
}

static lv_obj_t *s_restore_lock_overlay = NULL;   /* 아래 restore_lock_apply — 웹 잠금보다 위 */

static void web_lock_apply(void *arg)
{
    bool locked = (bool)(intptr_t)arg;
    if (locked) close_setting_popups();
    if (!locked) {
        if (s_web_lock_overlay) lv_obj_add_flag(s_web_lock_overlay, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    if (!s_web_lock_overlay) {
        s_web_lock_overlay = lv_obj_create(lv_layer_top());
        lv_obj_set_size(s_web_lock_overlay, LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_radius(s_web_lock_overlay, 0, 0);
        lv_obj_set_style_border_width(s_web_lock_overlay, 0, 0);
        lv_obj_set_style_bg_color(s_web_lock_overlay, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(s_web_lock_overlay, LV_OPA_80, 0);
        lv_obj_add_flag(s_web_lock_overlay, LV_OBJ_FLAG_CLICKABLE);  /* 아래 화면 터치 막음 */
        lv_obj_clear_flag(s_web_lock_overlay, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_flex_flow(s_web_lock_overlay, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(s_web_lock_overlay, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_row(s_web_lock_overlay, 30, 0);

        s_web_lock_msg = lv_label_create(s_web_lock_overlay);
        lv_obj_set_style_text_font(s_web_lock_msg, ui_font_get(UI_FONT_SIZE_30), 0);
        lv_obj_set_style_text_color(s_web_lock_msg, lv_color_white(), 0);

        lv_obj_t *btn = lv_button_create(s_web_lock_overlay);
        lv_obj_add_event_cb(btn, cb_web_lock_takeover, LV_EVENT_CLICKED, NULL);
        s_web_lock_btn_lbl = lv_label_create(btn);
        lv_obj_set_style_text_font(s_web_lock_btn_lbl, ui_font_get(UI_FONT_SIZE_24), 0);
    }
    lv_label_set_text(s_web_lock_msg, ui_str(STR_WEB_LOCK_MSG));          /* 언어가 바뀌었을 수 있어 띄울 때마다 */
    lv_label_set_text(s_web_lock_btn_lbl, ui_str(STR_WEB_LOCK_TAKEOVER));
    lv_obj_remove_flag(s_web_lock_overlay, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_web_lock_overlay);
    /* 2026-10-22 — 복원 중이면 복원 잠금이 위(넘겨받기 단추가 눌리지 않게) */
    if (s_restore_lock_overlay && !lv_obj_has_flag(s_restore_lock_overlay, LV_OBJ_FLAG_HIDDEN)) lv_obj_move_foreground(s_restore_lock_overlay);
    /* 화면이 꺼진 뒤에 웹이 접속한 경우 — 깨우기 막(첫 터치는 화면 켜기만)이 잠금 화면보다 위에 있어야 함. 아니면 꺼진 화면을
     * 눌러도 안 켜지고, 버튼 자리를 누르면 보이지 않는 채로 넘겨받기가 눌림 */
    if (s_screen_wake_overlay) lv_obj_move_foreground(s_screen_wake_overlay);
    pin_restack();   /* 2026-11-23 — PIN 잠금 막은 웹 잠금 화면보다 위(잠금을 먼저 풀어야 넘겨받기를 누를 수 있음) */
}

/* ════════════════════════════════════════════════════════════
 * 2026-10-22(사용자 설계 — 복원 중엔 웹 접속 때와 같은 잠금 화면) — 빈 SD(새 카드·포맷)에 내부 플래시
 * 측정 기록을 다시 옮기는 동안(10-22 실측 약 5분) 화면·웹이 측정 기록을 읽으면 옮기기 잠금을 기다리며 멈춤(그래프 갱신 88초).
 * 그동안 웹 잠금 화면과 같은 모양으로 덮고 터치를 막음(넘겨받기 단추 없음). 끝나면 걷음
 * ════════════════════════════════════════════════════════════ */
static lv_obj_t *s_restore_lock_msg = NULL;

static void restore_lock_apply(void *arg)
{
    (void)arg;
    bool on = stats_store_is_restoring();   /* 알림 순서가 바뀌어도 지금 상태대로 */
    if (!on) {
        if (s_restore_lock_overlay) lv_obj_add_flag(s_restore_lock_overlay, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    close_setting_popups();
    if (!s_restore_lock_overlay) {
        s_restore_lock_overlay = lv_obj_create(lv_layer_top());
        lv_obj_set_size(s_restore_lock_overlay, LV_PCT(100), LV_PCT(100));
        lv_obj_set_style_radius(s_restore_lock_overlay, 0, 0);
        lv_obj_set_style_border_width(s_restore_lock_overlay, 0, 0);
        lv_obj_set_style_bg_color(s_restore_lock_overlay, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(s_restore_lock_overlay, LV_OPA_80, 0);
        lv_obj_add_flag(s_restore_lock_overlay, LV_OBJ_FLAG_CLICKABLE);  /* 아래 화면 터치 막음 */
        lv_obj_clear_flag(s_restore_lock_overlay, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_flex_flow(s_restore_lock_overlay, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_flex_align(s_restore_lock_overlay, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        s_restore_lock_msg = lv_label_create(s_restore_lock_overlay);
        lv_obj_set_width(s_restore_lock_msg, LV_PCT(90));
        lv_label_set_long_mode(s_restore_lock_msg, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_align(s_restore_lock_msg, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(s_restore_lock_msg, ui_font_get(UI_FONT_SIZE_30), 0);
        lv_obj_set_style_text_color(s_restore_lock_msg, lv_color_white(), 0);
    }
    lv_label_set_text(s_restore_lock_msg, ui_str(STR_RESTORE_LOCK_MSG));   /* 언어가 바뀌었을 수 있어 띄울 때마다 */
    lv_obj_remove_flag(s_restore_lock_overlay, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_restore_lock_overlay);
    if (s_screen_wake_overlay) lv_obj_move_foreground(s_screen_wake_overlay);   /* 꺼진 화면의 첫 터치는 켜기만(웹 잠금과 같음) */
}

/* 기록 태스크(stats_wr)에서 불림(stats_store 잠금 밖) — on_stats_appended와 같이 ui_post로 */
static void on_stats_restoring(bool on)
{
    ui_post(restore_lock_apply, (void *)(intptr_t)on);
}

void ui_main_get_status_flags(bool *error, bool *warn, bool *sd_io_fail)
{
    if (error) *error = s_error_active;
    if (warn) *warn = s_warn_active;
    if (sd_io_fail) *sd_io_fail = s_sd_io_fail_active;
}

void ui_main_on_web_session_lock(bool locked)
{
    /* 웹서버·타이머 태스크에서 불림 — LVGL 작업은 LVGL 태스크로 넘김(이벤트 방식) */
    if (esp_lv_adapter_lock(-1) == ESP_OK) {
        lv_async_call(web_lock_apply, (void *)(intptr_t)locked);
        esp_lv_adapter_unlock();
    }
}

/* 2026-11-23 임시(사용자 — Summary 웹 주소를 눌러도 QR 팝업이 안 뜸. 합성 클릭으로는 뜸) — 실제 터치의 누름·뗌 좌표, 받은 객체,
 * 스크롤로 넘어갔는지를 경고 로그로(devlog_dump?lvl=we). 원인 찾으면 지움 */
static const char *hittest_name(lv_obj_t *o);
static void cb_touch_debug(lv_event_t *e)
{
    lv_indev_t *indev = lv_event_get_target(e);
    lv_point_t p;
    lv_indev_get_point(indev, &p);
    lv_obj_t *act = lv_indev_get_active_obj();
    ESP_LOGW("TOUCHDBG", "%s %d,%d obj=%s(%p) scroll=%p", lv_event_get_code(e) == LV_EVENT_PRESSED ? "press" : "release",
             (int)p.x, (int)p.y, hittest_name(act), (void *)act, (void *)lv_indev_get_scroll_obj(indev));
}

/* ui 초기화 끝에서 한 번 — 터치 입력마다 자동 꺼짐 타이머를 다시 시작하도록 걸고 타이머 생성 */
static void screen_power_init(void)
{
    for (lv_indev_t *indev = lv_indev_get_next(NULL); indev; indev = lv_indev_get_next(indev)) {
        if (lv_indev_get_type(indev) == LV_INDEV_TYPE_POINTER) {
            lv_indev_add_event_cb(indev, cb_touch_debug, LV_EVENT_PRESSED, NULL);    /* 11-23 임시 */
            lv_indev_add_event_cb(indev, cb_touch_debug, LV_EVENT_RELEASED, NULL);
            lv_indev_add_event_cb(indev, cb_screen_touch_activity, LV_EVENT_PRESSED, NULL);
        }
    }
    s_screen_off_timer = lv_timer_create(cb_screen_auto_off, 60000, NULL);
    screen_restart_auto_timer();
}

static void error_poll_tick(lv_timer_t *t)
{
    (void)t;
    char err[128];
    if (ui_log_get_pending_error(err, sizeof(err))) {
        screen_wake_for_alert();
        show_toast(err, lv_palette_main(LV_PALETTE_RED));
        s_error_active = true;
        update_logo_warning_display();
    }
    char warn[128];
    if (ui_log_get_pending_warn(warn, sizeof(warn))) {
        screen_wake_for_alert();
        show_toast(warn, lv_color_hex(0xFFCC00));
        s_warn_active = true;
        update_logo_warning_display();
    }
    if (s_toast && lv_tick_get() >= s_toast_expire_ms) {
        lv_obj_delete(s_toast);
        s_toast = NULL;
    }
    /* 2026-09-11 재설계 — 예전엔 에러는 재부팅 전까지 절대 안 지워지고 워닝만 팝업 확인 시
     * 전체 삭제됐는데(2026-08-11), 이제 에러/워닝 둘 다 에러목록 팝업(cb_logo_warning_tap)의
     * 행별 "지우기"/SD 전용 조치버튼으로 개별 해제되는 걸로 통일됨(사용자 지시: "앞으로
     * 경고, 에러를 같은 방식으로 처리하면 되지"). 여기 폴링에서는 지우기를 건드리지 않음 —
     * 새 항목이 생기는 것만 감지 */
}

static void set_checked(lv_obj_t *cb, bool checked)
{
    if (checked) lv_obj_add_state(cb, LV_STATE_CHECKED);
    else         lv_obj_remove_state(cb, LV_STATE_CHECKED);
}

static void update_lang_buttons(void)
{
    ui_lang_t lang = ui_lang_get();
    set_checked(s_btn_ko, lang == UI_LANG_KO);
    set_checked(s_btn_en, lang == UI_LANG_EN);
}

/* 카메라 리스트(설정탭)의 "비교 대상 없음" 상태(-1)로 되돌림 — 정의는 s_camera_count_prev
 * 선언부 근처(아래), 여기(refresh_lang_texts)보다 늦게 선언돼서 전방선언만 둠 */
static void force_camera_list_redraw(void);
/* 측정기 리스트(설정탭)의 동일 용도 — 정의는 s_sensor_count_prev 선언부 근처(아래) */
static void force_sensor_list_redraw(void);
/* 목록 개수 라벨("N개"/"N Pic.") 갱신 — 정의는 refresh_photo_list_ui 근처(아래) */
static void update_list_info_label(void);
/* 응답성 드롭다운 선택값의 도움말 텍스트 갱신 — 정의는 cb_response_interval_changed
 * 근처(아래) */
static void update_response_help_text(void);

static void refresh_lang_texts(void)
{
    /* 카메라 리스트(설정탭)/요약 리스트(상황판)는 내용이 안 바뀌면 다시 안 그리는
     * 최적화가 있어서(터치 반응성 문제로 도입) 언어만 바뀐 경우는 안 걸림 — 다음 tick에
     * 무조건 다시 그리도록 "비교 대상 없음" 상태로 되돌림(2026-08-01, 사용자 지적:
     * "연결 대기 중" 상태 문구가 언어 전환해도 항상 한글로 남아있던 버그) */
    force_camera_list_redraw();
    force_sensor_list_redraw();
    s_dash_count_prev = -1;

    lv_label_set_text(s_logo_title, ui_str(STR_LOGO_TITLE));
    lv_label_set_text(s_settings_btn_lbl, ui_str(STR_TAB_OPTION));

    if (s_option_tab_built) {
        for (ui_str_id_t id = STR_GROUP_CNTL; id <= STR_GROUP_SYSTEM; id++) {
            lv_label_set_text(s_group_title[id - STR_GROUP_CNTL], ui_str(id));
        }
        /* 언어 행(cntl_row)도 설정탭 안에 있음 — s_lang_label/s_btn_ko/s_btn_en 전부 */
        lv_label_set_text(s_lang_label, ui_str(STR_LABEL_LANGUAGE));
        update_lang_buttons();
    }

    lv_label_set_text(s_dash_title[0], ui_str(STR_PANEL_SUMMARY));
    lv_label_set_text(s_dash_title[1], ui_str(STR_GROUP_SENSOR));
    lv_label_set_text(s_dash_title[2], ui_str(STR_GROUP_CAMERA));
    lv_label_set_text(s_dash_title[3], ui_str(STR_PANEL_POWER_CONTROL));
    lv_label_set_text(s_sensor_empty, ui_str(STR_PANEL_NO_SENSOR));
    lv_label_set_text(s_camera_empty, ui_str(STR_PANEL_NO_CAMERA));
    lv_label_set_text_fmt(s_web_prefix_label, "%s: ", ui_str(STR_LABEL_WEB));
    lv_label_set_text(s_sensor_pending_lbl, ui_str(STR_LABEL_PENDING));
    lv_label_set_text(s_camera_pending_lbl, ui_str(STR_LABEL_PENDING));
    /* 사진이 이미 도착해서 플레이스홀더 라벨이 지워졌으면(display_photo 참고) NULL —
     * 그 상태에서 그냥 호출하면 지워진 객체를 건드리게 됨 */
    if (s_camera_photo_label) lv_label_set_text(s_camera_photo_label, ui_str(STR_PANEL_NO_PHOTO_YET));
    lv_label_set_text(s_camera_capture_lbl, ui_str(STR_BTN_CAPTURE_NOW));
    lv_label_set_text(s_camera_renew_lbl, ui_str(STR_BTN_RENEW_LIST));
    lv_label_set_text(s_camera_delete_all_lbl, ui_str(STR_BTN_DELETE_ALL));
    lv_label_set_text(s_list_title, ui_str(STR_PANEL_LIST));
    lv_label_set_text(s_picture_title, ui_str(STR_PANEL_PICTURE));
    update_list_info_label();

    /* 2026-08-08 — 새 라벨은 전부 여기 등록할 것(사용자 지시: "앞으로 모든 label은 그
     * 구조체에 넣어야해" — ui_str_id_t 테이블만으론 부족하고, 이 함수에도 반드시 같이
     * 추가해야 언어전환이 실제로 반영됨).
     * 2026-09-08(팝업→진짜 탭전환) — 통계/설정/로그 위젯은 이제 그 탭이 현재 선택돼있을
     * 때만 존재함(s_stats_tab_built/s_option_tab_built/s_log_tab_built 참고) — 다른 탭에
     * 가있으면 건드리지 않고 건너뜀(다시 그 탭으로 올 때 ui_str()로 새로 지어지므로 언어가
     * 밀릴 일은 없음) */
    if (s_option_tab_built) {
        lv_label_set_text(s_response_interval_label, ui_str(STR_LABEL_RESPONSE_INTERVAL));
        lv_label_set_text(s_adaptive_response_label, ui_str(STR_LABEL_ADAPTIVE_RESPONSE));
        lv_label_set_text(s_adaptive_help_label, ui_str(STR_HELP_ADAPTIVE_RESPONSE));
        lv_label_set_text(s_screen_off_label, ui_str(STR_LABEL_SCREEN_OFF));
        lv_label_set_text(s_restart_label, ui_str(STR_LABEL_RESTART_DEVICE));
        lv_label_set_text(s_restart_btn_lbl, ui_str(STR_BTN_RESTART));
        lv_label_set_text(s_pin_row_label, ui_str(STR_LABEL_PIN));
        lv_label_set_text(s_pin_change_btn_lbl, ui_str(STR_BTN_PIN_CHANGE));
        pin_refresh_settings_state();
        lv_label_set_text(s_auto_lock_label, ui_str(STR_LABEL_AUTO_LOCK));
        {
            uint16_t lock_sel = lv_dropdown_get_selected(s_auto_lock_dd);
            lv_dropdown_set_options(s_auto_lock_dd, ui_str(STR_OPT_AUTO_LOCK_LIST));
            lv_dropdown_set_selected(s_auto_lock_dd, lock_sel);
        }
        lv_label_set_text(s_time_label, ui_str(STR_LABEL_TIME));
        lv_label_set_text(s_time_set_btn_lbl, ui_str(STR_BTN_SET_TIME));
        lv_label_set_text(s_network_label, ui_str(STR_LABEL_NETWORK));
        lv_label_set_text(s_auto_connect_known_label, ui_str(STR_LABEL_AUTO_CONNECT_KNOWN));
        lv_label_set_text(s_auto_connect_new_label, ui_str(STR_LABEL_AUTO_CONNECT_NEW));
        if (s_slots_label) lv_label_set_text(s_slots_label, ui_str(STR_LABEL_SLOTS));
        /* 2026-08-29 버그수정 — 캡션을 무조건 "찾기"로 덮어쓰면 연결된 상태(캡션=SSID)일 때
         * 언어 전환 시 SSID가 사라지고 "찾기"로 잘못 바뀜. 현재 상태 기준으로 다시 계산 */
        refresh_network_right_zone();

        /* 드롭다운 옵션 문자열 자체도 언어별이라 다시 채워야 함 — lv_dropdown_set_options는
         * 선택 인덱스를 0으로 리셋시키므로, 지금 선택돼있던 인덱스를 기억했다가 그대로
         * 되돌려줘야 사용자가 고른 값이 언어 전환 때문에 조용히 바뀌지 않음.
         * 2026-09-18 — 촬영주기/XCLK는 이제 장치별 설정 팝업 소속(그 팝업이 열려있을 때만
         * 존재, sens_measure_dd와 마찬가지로 이 언어전환 목록엔 원래 없었음) */
        uint16_t response_sel = lv_dropdown_get_selected(s_response_interval_dd);
        lv_dropdown_set_options(s_response_interval_dd, ui_str(STR_OPT_RESPONSE_INTERVAL_LIST));
        lv_dropdown_set_selected(s_response_interval_dd, response_sel);
        update_response_help_text();  /* 도움말도 언어 전환 시 다시 채움(선택 인덱스는 그대로) */

        {
            char opts[64];
            snprintf(opts, sizeof(opts), "%s\n%s", ui_str(STR_NETWORK_MODE_AP), ui_str(STR_NETWORK_MODE_STA));
            lv_dropdown_set_options(s_network_mode_dd, opts);
        }
        /* 2026-08-29 버그수정 — 화면에 떠있던 선택 인덱스를 그대로 되돌리는 대신, 항상 진짜
         * 저장된 값(device_config)에서 다시 계산 — set_options()가 내부적으로 sel_opt_id/
         * sel_opt_id_orig를 리셋하는데, 되돌리는 과정에서 화면 표시는 맞아 보여도 내부 비교
         * 로직이 어긋나 "값 변경 → 재시작 확인 팝업"이 언어 전환 이후엔 안 뜨던 버그의 원인으로
         * 의심됨(사용자 리포트) */
        lv_dropdown_set_selected(s_network_mode_dd, device_config_get_wifi_ap_mode() ? 0 : 1);

        uint16_t adaptive_sel = lv_dropdown_get_selected(s_adaptive_response_dd);
        lv_dropdown_set_options(s_adaptive_response_dd, ui_str(STR_OPT_ADAPTIVE_RESPONSE_LIST));
        lv_dropdown_set_selected(s_adaptive_response_dd, adaptive_sel);

        uint16_t screen_sel = lv_dropdown_get_selected(s_screen_off_dd);
        lv_dropdown_set_options(s_screen_off_dd, ui_str(STR_OPT_SCREEN_OFF_LIST));
        lv_dropdown_set_selected(s_screen_off_dd, screen_sel);
    }

    /* 2026-09-08(연결 기능 주화면 이관) — 측정주기 위젯은 이제 개별설정 팝업(센서일 때만)
     * 소유. s_option_tab_built와 별개 조건 — Settings가 닫혀있어도 이 팝업만 열려있을 수
     * 있음 */
    if (s_device_popup && s_device_popup_is_sensor && s_sens_measure_dd) {
        uint16_t sens_measure_sel = lv_dropdown_get_selected(s_sens_measure_dd);
        lv_dropdown_set_options(s_sens_measure_dd, ui_str(STR_OPT_SENS_MEASURE_INTERVAL_LIST));
        lv_dropdown_set_selected(s_sens_measure_dd, sens_measure_sel);
        lv_label_set_text(s_sens_measure_label, ui_str(STR_LABEL_SENS_MEASURE_INTERVAL));
    }

    if (s_log_tab_built) {
        lv_label_set_text(s_dev_panel_title, ui_str(STR_PANEL_DEV_LOG));
        lv_label_set_text(s_log_panel_title, ui_str(STR_PANEL_GENERAL_LOG));
    }

    if (s_stats_tab_built) {
        lv_label_set_text(s_stats_overview_title, ui_str(STR_PANEL_STATS_OVERVIEW));
        /* 2026-09-07 버그수정(사용자 지적 — "항목/값/시간은 영문으로 안나와") — 이 라벨을
         * 생성부에서 지역변수로만 갖고 있어서 여기서 갱신할 방법이 아예 없었음(전역화 필요) */
        lv_label_set_text_fmt(s_stats_table_header_lbl, "%s / %s / %s", ui_str(STR_STATS_TABLE_HEADER_ITEM),
                               ui_str(STR_STATS_TABLE_HEADER_VALUE), ui_str(STR_STATS_TABLE_HEADER_TIME));
        lv_label_set_text(s_stats_prev_lbl, ui_str(STR_BTN_PREV_PAGE));
        lv_label_set_text(s_stats_next_lbl, ui_str(STR_BTN_NEXT_PAGE));
        lv_label_set_text(s_stats_jump_prev_lbl, ui_str(STR_BTN_JUMP_PREV10));
        lv_label_set_text(s_stats_jump_next_lbl, ui_str(STR_BTN_JUMP_NEXT10));
        lv_label_set_text(s_stats_delete_lbl, ui_str(STR_BTN_DELETE_STATS));

        uint16_t scale_sel = lv_dropdown_get_selected(s_stats_scale_dd);
        lv_dropdown_set_options(s_stats_scale_dd, ui_str(STR_STATS_SCALE_OPTIONS));
        lv_dropdown_set_selected(s_stats_scale_dd, scale_sel);
    }
}

/* 실제 반영(ui_lang_set — s_lang 갱신 + nvs 저장)이 끝난 뒤에만 라디오/라벨을 갱신한다
 * (refresh_lang_texts 안의 update_lang_buttons가 두 체크박스 상태를 최종 확정) — 클릭
 * 이벤트 처리 자체가 LVGL 싱글스레드 루프 안에서 끝까지 실행되고 나서야 다음 입력을
 * 받아들이므로, 이 함수가 도는 동안은 다른 입력도 자연히 막힌다(SendMessage와 동일한
 * 성격). 화면에 "선택됨"을 먼저 보여주고 나중에 실제로 반영하는 방식(PostMessage 성격)은
 * 반영이 실패해도 화면은 계속 성공한 것처럼 보일 수 있어서 쓰지 않기로 함.
 * 이미 선택된 언어를 다시 누른 경우엔 nvs 쓰기만 생략(불필요한 플래시 쓰기 방지) —
 * update_lang_buttons는 여전히 호출해서 LVGL이 클릭 시 자동으로 토글한 체크박스 상태를
 * 되돌린다. */
static void cb_lang_ko(lv_event_t *e)
{
    (void)e;
    if (ui_lang_get() != UI_LANG_KO) ui_lang_set(UI_LANG_KO);
    refresh_lang_texts();
}

static void cb_lang_en(lv_event_t *e)
{
    (void)e;
    if (ui_lang_get() != UI_LANG_EN) ui_lang_set(UI_LANG_EN);
    refresh_lang_texts();
}

/* ════════════════════════════════════════════════════════════
 * 공용 모달 팝업 — 화면 전체 반투명 오버레이 + 가운데 박스
 * ════════════════════════════════════════════════════════════ */
static void cb_modal_close(lv_event_t *e)
{
    lv_obj_t *btn = lv_event_get_target(e);
    /* btn -> btn_row -> box -> overlay : 3단계 위로 올라가야 오버레이(반투명 배경)까지
     * 같이 지워짐 — box만 지우면 오버레이가 화면에 그대로 남음 */
    lv_obj_t *overlay = lv_obj_get_parent(lv_obj_get_parent(lv_obj_get_parent(btn)));
    lv_obj_delete(overlay);
    resume_bg_timers();
}

/* 2026-09-04(사용자 설계: "PC 원격제어처럼", 웹 입력 합성용) — 방금 만들어진 모달을
 * 기억해둠. 웹이 row를 탭 합성한 직후(같은 LVGL 처리 안에서, 팝업 생성엔 무선 왕복이
 * 없어 동기적으로 이어짐) 이 안에서 확인 버튼을 찾아 또 탭 합성하는 데 씀 */
static lv_obj_t *s_last_modal = NULL;

static lv_obj_t *create_modal(void)
{
    pause_bg_timers();
    lv_obj_t *overlay = lv_obj_create(lv_screen_active());
    lv_obj_set_size(overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(overlay, lv_color_black(), 0);
    /* 2026-09-07(사용자 지시 — malloc 멈춤 근본원인) — 반투명(LV_OPA_50)이면 뒤 화면과
     * 알파블렌딩해야 해서 LVGL이 별도 합성 레이어버퍼를 malloc해야 함(lv_draw_layer_alloc_buf).
     * 내부RAM이 빠듯한 지금 상태에서 이 malloc이 heap을 뒤지느라 몇 초씩 멈추는 원인이었음
     * (찾기 팝업, 페어링 확인팝업 둘 다 이걸로 멈췄음) — 완전 불투명이면 이 레이어버퍼
     * 자체가 필요 없어짐 */
    lv_obj_set_style_bg_opa(overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(overlay, 0, 0);
    lv_obj_set_style_radius(overlay, 0, 0);

    /* 2026-09-18(사용자 지시 — "전에 팝업 컨벤션 정할 때... 폭을 화면 2/3으로", 프로젝트
     * 전역 컨벤션으로 저장: project_cntl_modal_popup_width_convention) — 고정 420px 대신
     * 화면 폭의 2/3. 높이는 여전히 가변(LV_SIZE_CONTENT) — 고정폭이 의미 없다고 이전에
     * 정리됐던 부분 그대로 유지 */
    lv_obj_t *box = lv_obj_create(overlay);
    lv_obj_set_size(box, LV_PCT(67), LV_SIZE_CONTENT);
    lv_obj_center(box);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    s_last_modal = box;
    return box;
}

/* 팝업 타이틀바 색상 분류(2026-09-18 컨벤션 — 종류/타이틀문구/색상/버튼 표) — Warning은
 * 파괴적/되돌리기 부담있는 조치, 일반은 정보전달/일상적 선택. 색상과 버튼구조는 독립적인
 * 축이라(예: SD 실패 알림은 Warning색이지만 버튼은 알림구조인 Close 하나) kind는 색상만
 * 결정하고 버튼은 각 호출부가 STR_BTN_*로 직접 고름 */
typedef enum {
    MODAL_KIND_WARNING,
    MODAL_KIND_NORMAL,
} modal_kind_t;

/* box 최상단에 여백 없이 좌우 끝까지 붙는 타이틀바(Windows 팝업 스타일, 2026-09-18 사용자
 * 지시) — box의 기본 패딩을 음수 마진으로 상쇄해서 가장자리까지 닿게 하고, clip_corner로
 * box의 둥근 모서리를 타이틀바 위쪽 모서리가 자동으로 따라가게 함(각 팝업마다 radius를
 * 따로 맞출 필요 없음). create_modal() 직후, 다른 자식을 추가하기 전에 호출해야
 * 첫 자식이 되어 최상단에 옴 */
static void create_modal_title(lv_obj_t *box, ui_str_id_t title_id, modal_kind_t kind)
{
    lv_obj_set_style_clip_corner(box, true, 0);

    /* 2026-09-18(사용자 지적 — "1픽셀 정도 배경이 남아보인다") — border_width를 margin으로
     * 상쇄하는 계산은 여전히 미세한 틈을 남김(경계선 자체의 안티에일리어싱/좌표계 오차로
     * 추정). 근본적으로 border를 아예 없애서(box 테두리는 검정 오버레이 위 bg_color 대비로도
     * 충분히 구분됨) 상쇄 대상 자체를 지워 틈이 생길 여지를 없앰 */
    lv_obj_set_style_border_width(box, 0, 0);

    lv_coord_t pad_top   = lv_obj_get_style_pad_top(box, LV_PART_MAIN);
    lv_coord_t pad_left  = lv_obj_get_style_pad_left(box, LV_PART_MAIN);
    lv_coord_t pad_right = lv_obj_get_style_pad_right(box, LV_PART_MAIN);

    lv_color_t bg_color   = (kind == MODAL_KIND_WARNING) ? lv_palette_main(LV_PALETTE_YELLOW) : lv_palette_main(LV_PALETTE_BLUE);
    lv_color_t text_color = (kind == MODAL_KIND_WARNING) ? lv_color_black() : lv_color_white();

    lv_obj_t *title_bar = lv_obj_create(box);
    lv_obj_set_width(title_bar, LV_PCT(100));
    lv_obj_set_height(title_bar, LV_SIZE_CONTENT);
    lv_obj_set_style_margin_top(title_bar, -pad_top, 0);
    lv_obj_set_style_margin_left(title_bar, -pad_left, 0);
    lv_obj_set_style_margin_right(title_bar, -pad_right, 0);
    lv_obj_set_style_radius(title_bar, 0, 0);
    lv_obj_set_style_bg_color(title_bar, bg_color, 0);
    lv_obj_set_style_bg_opa(title_bar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(title_bar, 0, 0);
    lv_obj_set_style_pad_hor(title_bar, 12, 0);
    lv_obj_set_style_pad_ver(title_bar, 6, 0);

    lv_obj_t *title = lv_label_create(title_bar);
    lv_label_set_text(title, ui_str(title_id));
    lv_obj_set_style_text_font(title, ui_font_get(UI_FONT_SIZE_24), 0);
    lv_obj_set_style_text_color(title, text_color, 0);
}

/* 2026-09-08 — 통계/설정 전체화면 팝업 전용 배경. create_modal()과 같은 이유(레이어버퍼
 * malloc 회피)로 완전 불투명이지만, 420px 고정폭 대화상자가 아니라 화면 전체를 채우는
 * 콘텐츠 컨테이너라 별도 헬퍼로 분리. lv_tabview가 없어졌으므로 이 팝업들이 이제 유일한
 * 진입/이탈 UI를 제공함(닫기 버튼) */
static lv_obj_t *create_page_popup(void)
{
    lv_obj_t *overlay = lv_obj_create(lv_screen_active());
    lv_obj_set_size(overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_opa(overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(overlay, 0, 0);
    lv_obj_set_style_radius(overlay, 0, 0);
    lv_obj_set_style_pad_all(overlay, 0, 0);
    lv_obj_set_flex_flow(overlay, LV_FLEX_FLOW_COLUMN);
    return overlay;
}

/* 팝업 헤더 공용(제목 좌, 닫기 우) — 심볼폰트 글리프 누락 위험 회피를 위해 network_chevron과
 * 동일하게 순수 ASCII "X" 사용 */
static lv_obj_t *add_page_popup_header(lv_obj_t *popup, const char *title, lv_event_cb_t close_cb,
                                       lv_obj_t **title_lbl_out)
{
    lv_obj_t *header = lv_obj_create(popup);
    lv_obj_set_size(header, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(header, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(header, 0, 0);
    lv_obj_set_style_pad_hor(header, 12, 0);
    lv_obj_set_style_pad_ver(header, 6, 0);

    lv_obj_t *title_lbl = lv_label_create(header);
    lv_label_set_text(title_lbl, title);
    /* 2026-09-08(사용자 지시 — 팝업 제목도 크게, 볼드는 메모리 때문에 생략) */
    lv_obj_set_style_text_font(title_lbl, ui_font_get(UI_FONT_SIZE_24), 0);
    if (title_lbl_out) *title_lbl_out = title_lbl;

    lv_obj_t *close_btn = lv_button_create(header);
    /* 2026-09-08(사용자 지시 — "닫힘(X표) 배경을 빨간색으로") */
    lv_obj_set_style_bg_color(close_btn, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_set_style_bg_opa(close_btn, LV_OPA_COVER, 0);
    lv_obj_add_event_cb(close_btn, close_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *close_lbl = lv_label_create(close_btn);
    lv_label_set_text(close_lbl, "X");
    lv_obj_set_style_text_color(close_lbl, lv_color_white(), 0);
    lv_obj_set_style_text_font(close_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    return header;
}

static lv_obj_t *add_modal_button(lv_obj_t *btn_row, ui_str_id_t text_id, lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *btn = lv_button_create(btn_row);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    /* 2026-09-04(웹 합성용) — lv_event_dsc_t는 공개 API에서 불투명해서 등록된 콜백을 밖에서
     * 못 읽음. 대신 위젯 자체의 범용 user_data(이벤트 콜백의 user_data와는 별개 슬롯)에
     * 콜백 함수포인터를 그대로 저장 — find_widget_by_event_cb()가 이걸로 찾음 */
    lv_obj_set_user_data(btn, (void *)cb);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, ui_str(text_id));
    lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    if (s_action_btn_width > 0) lv_obj_set_width(btn, s_action_btn_width);
    lv_obj_center(lbl);  /* 폭 통일로 버튼이 레이블보다 넓어진 경우 텍스트 중앙정렬(2026-08-09) */
    return btn;
}

/* 팝업 하단 버튼 줄 — 오른쪽 정렬(모달 박스의 마지막 자식이라 세로로는 이미 맨 아래) */
static lv_obj_t *create_modal_btn_row(lv_obj_t *box)
{
    lv_obj_t *btn_row = lv_obj_create(box);
    lv_obj_set_size(btn_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(btn_row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(btn_row, 0, 0);
    return btn_row;
}

/* 2026-09-09(사용자 지적 — "E0007 과 그 뒤의 깨진 글자") — ui_log.c의 ui_log_err_desc()는
 * s_err_table이 하드코딩 한글 문자열이라(이번 세션 영문화 작업에서 빠뜨림) 비트맵 폰트로는
 * 깨져 보였고, 게다가 코드 4개가 테이블에 아예 없어서 "알 수 없는 에러" 폴백으로 떨어졌음
 * (device_config 버전업으로 부팅 때마다 뜨는 5007 CONFIG_FILE_MISMATCH가 바로 이 경우).
 * ui_log.c는 photo_rx.c 같은 하위 모듈에서도 쓰는 저수준 모듈이라 ui_strings 의존을
 * 새로 얹지 않고, ui_str()을 이미 쓰는 이 파일(ui_main.c)에 매핑을 둠 — ui_log.h의
 * UI_ERR_* 순서와 1:1 대응 */
static ui_str_id_t err_code_to_desc_str(int code)
{
    switch (code) {
        case UI_ERR_RECV_BUF_ALLOC:        return STR_ERR_DESC_RECV_BUF_ALLOC;
        case UI_ERR_PANEL_BUF_ALLOC:       return STR_ERR_DESC_PANEL_BUF_ALLOC;
        case UI_ERR_STA_CRED_ALLOC:        return STR_ERR_DESC_STA_CRED_ALLOC;
        case UI_ERR_NOT_PAIRED:            return STR_ERR_DESC_NOT_PAIRED;
        case UI_ERR_TX_QUEUE_FULL:         return STR_ERR_DESC_TX_QUEUE_FULL;
        case UI_ERR_CHUNK_MISSING:         return STR_ERR_DESC_CHUNK_MISSING;
        case UI_ERR_CRC_MISMATCH:          return STR_ERR_DESC_CRC_MISMATCH;
        case UI_ERR_DECODE_FAIL:           return STR_ERR_DESC_DECODE_FAIL;
        case UI_ERR_CAPTURE_FAILED:        return STR_ERR_DESC_CAPTURE_FAILED;
        case UI_ERR_CAPTURE_NORESPONSE:    return STR_ERR_DESC_CAPTURE_NORESPONSE;
        case UI_ERR_AUTO_CAPTURE_GAVEUP:   return STR_ERR_DESC_AUTO_CAPTURE_GAVEUP;   /* 2026-10-22 */
        case UI_ERR_FONT_FILE_MISSING:     return STR_ERR_DESC_FONT_FILE_MISSING;
        case UI_ERR_FONT_BUF_ALLOC:        return STR_ERR_DESC_FONT_BUF_ALLOC;
        case UI_ERR_FONT_FILE_OPEN:        return STR_ERR_DESC_FONT_FILE_OPEN;
        case UI_ERR_FONT_CREATE:           return STR_ERR_DESC_FONT_CREATE;
        case UI_ERR_HTTPD_START:           return STR_ERR_DESC_HTTPD_START;
        case UI_ERR_RTC_SET_FAILED:        return STR_ERR_DESC_RTC_SET_FAILED;
        case UI_ERR_CONFIG_FILE_MISMATCH:  return STR_ERR_DESC_CONFIG_FILE_MISMATCH;
        case UI_ERR_SD_MOUNT_FAILED:       return STR_ERR_DESC_SD_MOUNT_FAILED;
        case UI_ERR_SD_IO_FAIL:            return STR_ERR_DESC_SD_IO_FAIL;
        case UI_ERR_TOUCH_INIT_FAIL:       return STR_ERR_DESC_TOUCH_INIT_FAIL;
        case UI_ERR_BRIDGE_NORESPONSE:     return STR_ERR_DESC_BRIDGE_NORESPONSE;
        case UI_ERR_CAN_BUS_OFF:           return STR_ERR_DESC_CAN_BUS_OFF;
        case UI_ERR_CAN_TX_STUCK:          return STR_ERR_DESC_CAN_TX_STUCK;
        case UI_ERR_BRIDGE2_NORESPONSE:    return STR_ERR_DESC_BRIDGE2_NORESPONSE;
        default:                           return STR_ERR_DESC_UNKNOWN;
    }
}

/* 워닝도 에러와 같은 방식(ui_log.c에 한글 설명을 두면 비트맵 폰트에서 깨짐) */
static ui_str_id_t warn_code_to_desc_str(int code)
{
    switch (code) {
        case UI_WARN_SD_BAD_ENTRY: return STR_WARN_DESC_SD_BAD_ENTRY;
        case UI_WARN_BACKUP_DUE:   return STR_WARN_DESC_BACKUP_DUE;   /* 2026-10-15 */
        case UI_WARN_SD_NOT_DUAL:      return STR_WARN_DESC_SD_NOT_DUAL;       /* 2026-10-22 */
        case UI_WARN_SD_VOL_REPAIRED:  return STR_WARN_DESC_SD_VOL_REPAIRED;
        case UI_WARN_SD_VOL_FAILED:    return STR_WARN_DESC_SD_VOL_FAILED;
        default:                   return STR_WARN_DESC_UNKNOWN;
    }
}

/* 경고 로고 탭 — 지금까지 쌓인 에러+워닝 코드를 전부 목록으로 보여줌(2026-08-01, 사용자
 * 지시: "로고를 찍으면 error code를 보여주는 팝업... 누적된 게 있으면 여러 개를
 * 보여줄 수도"). 에러는 "Exxxx"(빨강), 워닝은 "Wxxxx"(어두운 노랑 — 팝업 배경이 밝아서
 * 원래 아이콘/토스트에 쓰는 밝은 노랑 0xFFCC00은 가독성이 떨어짐, 2026-08-11 사용자 지시
 * 반영) 한 줄씩, 각 행마다 자기 조치버튼(지우기, 또는 SD 코드면 재연결/포맷) —
 * 2026-09-11 재설계, [[project_cntl_popup_close_vs_action_buttons]] */
/* 지우기 버튼(행별) — 2026-09-11 재설계, [[project_cntl_popup_close_vs_action_buttons]].
 * code는 lv_obj_add_event_cb()의 user_data로 정수를 그대로 캐스팅해서 받음(별도 할당 불필요,
 * 흔한 관례) */
static void cb_dismiss_error_row(lv_event_t *e)
{
    int code = (int)(intptr_t)lv_event_get_user_data(e);
    ui_log_clear_one_error(code);
    lv_obj_t *btn = lv_event_get_target(e);
    lv_obj_delete(lv_obj_get_parent(btn));  /* btn의 부모 = 그 행(row) 컨테이너 */
    sync_error_warn_active_from_history();
}

static void cb_dismiss_warn_row(lv_event_t *e)
{
    int code = (int)(intptr_t)lv_event_get_user_data(e);
    ui_log_clear_one_warn(code);
    lv_obj_t *btn = lv_event_get_target(e);
    lv_obj_delete(lv_obj_get_parent(btn));
    sync_error_warn_active_from_history();
}

/* 2026-09-11(재설계 — [[project_cntl_popup_close_vs_action_buttons]]) — 목록의 각 행이
 * 자기 조치버튼(재연결/포맷/지우기)을 갖는 구조라 "팝업 전체가 하나의 결정"이 아님 → X로만
 * 닫힘(하단 확인버튼 없음). create_modal()의 고정폭(420px)은 이 용도엔 좁아서(재연결+포맷
 * 버튼이 한 행에 다 안 들어감) 재사용 안 하고 화면비율 기반으로 직접 만듦(사용자 지시 —
 * "화면이 바뀔 수 있으니 고정폭 대신 비율로") */
/* 2026-09-18(사용자 지시 — "전화면 팝업 형태가 낫겠어") — 80% 폭 박스가 어두운 배경 위에
 * 뜬 유사 모달이 아니라, Settings/Stats/Set Time과 동일하게 화면을 완전히 채우는 진짜
 * 전체화면 셸. create_modal()류의 3단계 부모워크(cb_modal_close)를 못 쓰므로 static
 * 핸들+전용 닫기 콜백 패턴(다른 전체화면 팝업들과 동일)을 씀 */
static lv_obj_t *s_error_warn_popup = NULL;

static void cb_close_error_warn_popup(lv_event_t *e)
{
    (void)e;
    if (!s_error_warn_popup) return;
    lv_obj_delete(s_error_warn_popup);
    s_error_warn_popup = NULL;
    resume_bg_timers();
}

static void cb_logo_warning_tap(lv_event_t *e)
{
    (void)e;
    if (s_error_warn_popup) return;  /* 이미 열려있음 */

    int err_codes[UI_ERR_HISTORY_CAP];
    int err_n = ui_log_get_error_history(err_codes, UI_ERR_HISTORY_CAP);
    int warn_codes[UI_WARN_HISTORY_CAP];
    int warn_n = ui_log_get_warn_history(warn_codes, UI_WARN_HISTORY_CAP);

    pause_bg_timers();
    s_error_warn_popup = create_page_popup();
    lv_obj_t *box = s_error_warn_popup;
    s_last_modal = box;

    add_page_popup_header(box, ui_str(STR_TITLE_ERROR_LIST), cb_close_error_warn_popup, NULL);

    if (err_n == 0 && warn_n == 0) {
        lv_obj_t *lbl = lv_label_create(box);
        lv_label_set_text(lbl, ui_str(STR_ERROR_LIST_EMPTY));
        lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    } else {
        for (int i = 0; i < err_n; i++) {
            int code = err_codes[i];
            lv_obj_t *row = lv_obj_create(box);
            lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
            lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
            lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_border_width(row, 0, 0);

            char buf[160];
            snprintf(buf, sizeof(buf), "E%04d %s", code, ui_str(err_code_to_desc_str(code)));
            lv_obj_t *lbl = lv_label_create(row);
            lv_label_set_text(lbl, buf);
            lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_set_style_text_color(lbl, lv_palette_main(LV_PALETTE_RED), 0);

            /* 2026-09-11(재설계 — 사용자 지시: "단순 재시도만으론... 무한루프잖아",
             * "Resolve 누르면 포맷할지 재마운트할지 묻는 팝업") — 5008/5009 둘 다 코드별
             * 전용 버튼 대신 공용 "해결"(Resolve) 버튼 하나 → 선택팝업(cb_sd_resolve_tap)에서
             * 포맷/재연결 아무거나 고를 수 있음(코드에 따라 하나로 강제하지 않음). SD 코드
             * 둘은 수동 지우기 버튼을 안 줌(검증 후에만 지워짐, 사용자 지시) */
            if (code == UI_ERR_SD_MOUNT_FAILED || code == UI_ERR_SD_IO_FAIL) {
                add_modal_button(row, STR_BTN_SD_RESOLVE, cb_sd_resolve_tap, NULL);
            } else {
                add_modal_button(row, STR_BTN_DISMISS, cb_dismiss_error_row, (void *)(intptr_t)code);
            }
        }
        for (int i = 0; i < warn_n; i++) {
            int code = warn_codes[i];
            lv_obj_t *row = lv_obj_create(box);
            lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
            lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
            lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_border_width(row, 0, 0);

            char buf[160];
            snprintf(buf, sizeof(buf), "W%04d %s", code, ui_str(warn_code_to_desc_str(code)));
            lv_obj_t *lbl = lv_label_create(row);
            lv_label_set_text(lbl, buf);
            lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_set_style_text_color(lbl, lv_color_hex(0xB8860B), 0);

            add_modal_button(row, STR_BTN_DISMISS, cb_dismiss_warn_row, (void *)(intptr_t)code);
        }
    }
}

/* 2026-11-23(사용자 결정 — 원격 접속 QR) — QR 하나가 상태에 따라: 서버(EMQX) 연결 → 원격 웹앱(Pages + 접속 정보),
 * 아니면 현장 주소(AP면 콘 AP 주소, 아니면 공유기에서 받은 IP). base_len = 화면 글자로 보일 앞부분 길이(원격은 웹앱 주소까지).
 * Summary 웹 주소 글자와 QR 팝업이 같이 씀. LVGL 태스크 전용 버퍼.
 * 예전 바깥 주소(notify.cfg click=, 포트 포워딩 — 10-03)는 원격 웹앱으로 바뀌어 여기엔 안 씀(알림 링크에는 그대로) */
typedef enum { WEB_QR_REMOTE, WEB_QR_LOCAL_STA, WEB_QR_LOCAL_AP } web_qr_kind_t;
/* 2026-12-01(사용자 결정 — System 판넬 웹 주소 한 줄에 "로컬 <IP> · 인터넷" 두 링크, 누른 쪽의 QR 하나) — 두 주소를 따로.
 * 로컬 = 공유기에서 받은 IP(또는 콘 AP 주소), 인터넷 = 서버(EMQX)에 붙어 있을 때만 원격 웹앱(Pages + 접속 정보). LVGL 태스크 전용 버퍼.
 * (11-23엔 QR 하나가 상태에 따라 바뀌었음 — 서버에 붙으면 로컬 주소를 얻을 길이 없었음) */
static const char *web_local_url(web_qr_kind_t *kind)
{
    static char s_loc[48];
    if (kind) *kind = device_config_get_wifi_ap_mode() ? WEB_QR_LOCAL_AP : WEB_QR_LOCAL_STA;
    const char *ip = wifi_sta_get_own_ip_str();
    if (ip[0] == '\0') s_loc[0] = '\0';
    else snprintf(s_loc, sizeof(s_loc), "http://%s:80", ip);
    return s_loc;
}
static const char *web_remote_url(void)   /* 서버에 안 붙어 있으면 "" */
{
    static char s_rem[400];
    size_t bl = 0;
    if (cloud_link_is_connected() && cloud_link_web_qr_url(s_rem, sizeof(s_rem), &bl)) return s_rem;
    s_rem[0] = '\0';
    return s_rem;
}

/* 2026-08-30(사용자 지시: "상단 로고(플렉스팜)을 눌렀을 때 URL QR 팝업 띄워줘", "아이콘 말고,
 * 로고문자에" — s_logo_icon은 이미 cb_logo_warning_tap에 쓰이므로 겹치지 않게 s_logo_title
 * (텍스트)에만 새로 바인딩) 대시보드 웹 URL을 QR코드로 보여줌 — 폰으로 IP 직접 입력할
 * 필요 없이 카메라로 스캔해서 바로 접속 */
static void cb_logo_title_tap(lv_event_t *e)
{
    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_WEB_QR, MODAL_KIND_NORMAL);

    /* 2026-11-23(사용자 결정) — 콘이 서버(EMQX)에 붙어 있으면 원격 웹앱(접속 정보를 주소에 숨김 — 사용자는 PIN만),
     * 아니면 현장 주소(공유기 IP 또는 콘 AP). 왜 그 QR인지·밖에서 되는지를 문장으로 알림. 현장 주소만 글자로도 보임 */
    web_qr_kind_t kind = WEB_QR_REMOTE;
    const char *url = lv_event_get_user_data(e) ? web_remote_url() : web_local_url(&kind);   /* 2026-12-01 — 누른 링크의 주소 */
    if (url[0] == '\0') {
        lv_obj_t *lbl = lv_label_create(box);
        lv_label_set_text(lbl, ui_str(STR_MSG_WEB_QR_NO_IP));
        lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    } else {
        lv_obj_t *how = lv_label_create(box);
        lv_obj_set_width(how, LV_PCT(100));
        lv_label_set_long_mode(how, LV_LABEL_LONG_WRAP);
        lv_label_set_text(how, ui_str(STR_QR_HOW));
        lv_obj_set_style_text_font(how, ui_font_get(UI_FONT_SIZE_18), 0);

        /* 화면이 가로(480 높이)라 위아래로 쌓으면 넘침(11-23 실기 — 제목이 잘림) → QR 왼쪽, 설명 오른쪽 */
        lv_obj_t *row = lv_obj_create(box);
        lv_obj_remove_style_all(row);
        lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_column(row, 16, 0);
        lv_obj_remove_flag(row, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *qr = lv_qrcode_create(row);
        lv_qrcode_set_size(qr, 200);
        lv_qrcode_set_dark_color(qr, lv_color_black());
        lv_qrcode_set_light_color(qr, lv_color_white());
        lv_qrcode_update(qr, url, strlen(url));

        lv_obj_t *col = lv_obj_create(row);
        lv_obj_remove_style_all(col);
        lv_obj_set_height(col, LV_SIZE_CONTENT);
        lv_obj_set_flex_grow(col, 1);
        lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_style_pad_row(col, 10, 0);

        lv_obj_t *why = lv_label_create(col);
        lv_obj_set_width(why, LV_PCT(100));
        lv_label_set_long_mode(why, LV_LABEL_LONG_WRAP);
        lv_label_set_text(why, ui_str(kind == WEB_QR_REMOTE ? STR_QR_REMOTE : kind == WEB_QR_LOCAL_AP ? STR_QR_LOCAL_AP : STR_QR_LOCAL_STA));
        lv_obj_set_style_text_font(why, ui_font_get(UI_FONT_SIZE_18), 0);
        if (kind != WEB_QR_REMOTE) lv_obj_set_style_text_color(why, lv_palette_main(LV_PALETTE_ORANGE), 0);

        if (kind != WEB_QR_REMOTE) {   /* 원격 주소는 접속 정보가 들어 있어 글자로는 안 보임 */
            lv_obj_t *url_lbl = lv_label_create(col);
            lv_obj_set_width(url_lbl, LV_PCT(100));
            lv_label_set_long_mode(url_lbl, LV_LABEL_LONG_WRAP);
            lv_label_set_text(url_lbl, url);
            lv_obj_set_style_text_font(url_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
        }
    }

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CLOSE, cb_modal_close, NULL);
}

/* ════════════════════════════════════════════════════════════
 * 예취소(Yes/Cancel) 공용 확인 팝업 — 연결해제/사진삭제/전체삭제 등 "예/취소로 묻고 예를
 * 누르면 콜백 실행" 패턴이 반복돼서 공통화(2026-08-01). LVGL 이벤트 콜백은 시그니처가
 * 고정이라 실제 콜백+ctx는 static 구조체 하나에 담아 트램폴린으로 전달 — 모달은 한 번에
 * 하나만 뜨므로 static 싱글턴으로 충분(재진입 없음).
 * ════════════════════════════════════════════════════════════ */
typedef void (*confirm_yes_fn_t)(void *ctx);

typedef struct {
    confirm_yes_fn_t fn;
    void *ctx;
} confirm_popup_state_t;

static confirm_popup_state_t s_confirm_state;

static void cb_confirm_yes_trampoline(lv_event_t *e)
{
    confirm_popup_state_t *st = (confirm_popup_state_t *)lv_event_get_user_data(e);
    confirm_yes_fn_t fn = st->fn;
    void *ctx = st->ctx;
    cb_modal_close(e);
    if (fn) fn(ctx);
}

/* kind(2026-09-18 팝업 컨벤션) — WARNING: 파괴적/되돌리기 부담있는 조치(삭제/포맷/재시작
 * 등), 버튼 Yes/No. NORMAL: 일상적 선택(연결해제 등), 버튼 OK/Cancel. 문구 자체는 호출부가
 * 준비해서 넘기므로 Yes/No든 OK/Cancel이든 답할 수 있게 서술하는 건 호출부 책임 */
static void show_confirm_popup(const char *message, modal_kind_t kind, confirm_yes_fn_t on_yes, void *ctx)
{
    s_confirm_state.fn  = on_yes;
    s_confirm_state.ctx = ctx;

    lv_obj_t *box = create_modal();
    create_modal_title(box, kind == MODAL_KIND_WARNING ? STR_TITLE_WARNING : STR_TITLE_CONFIRM, kind);

    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text(msg, message);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);  /* 2026-08-29 — 긴 메시지 워드랩(사용자 지적) */
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    /* 2026-09-18(사용자 지시 — "요즘은 긍정이 오른쪽임. No-Yes, Cancel-OK로 통일") */
    if (kind == MODAL_KIND_WARNING) {
        add_modal_button(btn_row, STR_BTN_NO, cb_modal_close, NULL);
        add_modal_button(btn_row, STR_BTN_YES, cb_confirm_yes_trampoline, &s_confirm_state);
    } else {
        add_modal_button(btn_row, STR_BTN_CANCEL, cb_modal_close, NULL);
        add_modal_button(btn_row, STR_BTN_CONFIRM, cb_confirm_yes_trampoline, &s_confirm_state);
    }
}

/* 2026-09-10(사용자 설계 — "할당된 용량의 90%가 될 때 10%만큼 오래된 걸 지우겠다는 팝업을
 * 띄운다") — 확인/취소가 아니라 이미 실행된 정리를 알리는 안내뿐(show_confirm_popup과
 * 달리 버튼 하나, QR팝업과 동일 패턴). 제목=알림(2026-09-18 컨벤션)이라 버튼도 Close만 */
static void show_storage_cleanup_popup(const char *category_name, uint32_t deleted_count)
{
    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_NOTICE, MODAL_KIND_NORMAL);

    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text_fmt(msg, ui_str(STR_MSG_STORAGE_CLEANUP), category_name, (unsigned)deleted_count);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CLOSE, cb_modal_close, NULL);
}

/* ════════════════════════════════════════════════════════════
 * SD 저장소 상태/복구 — [[project_cntl_sd_reliability_redesign_2026_09_10]]
 * "SD 조회 fail이면 즉시 중단, 사용자에게 알리고, 재연결/포맷으로 대응"(사용자 설계).
 * 2026-09-11 재설계(사용자 지시) — "상태 버튼이 빨간색으로 되야하는 중대한 에러", "토스트도
 * 떠야하고" — 새로 만들지 않고 기존 상태아이콘/토스트 메커니즘(ui_log_add_err +
 * error_poll_tick, s_error_active/s_sd_io_fail_active OR조건)을 그대로 재사용. 조치(재연결/
 * 포맷)는 상태아이콘 탭 팝업(cb_logo_warning_tap)에 통합 — 라벨 자체의 별도 팝업은 없앰
 * (사용자 지시: "상태버튼을 눌러서 조치하라고 문구 표시"). report_sd_io_fail()은 통계탭
 * 읽기 회로차단기(stats_store_had_io_error() 감지 시 refresh_stats_page()가 호출)가 세팅하는
 * 진입점 — 이 플래그가 서면 재연결/포맷으로 사용자가 실제로 해소하기 전까지 유지됨(조용히
 * 넘어가면 또 같은 실패를 반복 무시하게 됨) */

/* s_sd_io_fail_active 세팅(+로그+토스트/아이콘) — 라벨 갱신은 호출부가 직접 하거나
 * refresh_storage_status_label()을 부름. report_sd_io_fail()과 refresh_storage_status_label()
 * 내부의 I/O 실패 감지 둘 다 이걸 거치므로, refresh_storage_status_label() 자기 자신이
 * 이 함수를 부르면 안 됨(순환호출) — refresh_storage_status_label()은 이 함수 대신
 * 플래그를 직접 세팅하고 즉시 리턴 */
static void mark_sd_io_fail(const char *context)
{
    if (!s_sd_io_fail_active) {
        ESP_LOGE(TAG, "SD I/O error (%s) - SD access circuit breaker on until recovery (reconnect/format)", context);
        ui_log_add_err(UI_ERR_SD_IO_FAIL, "SD I/O failure (%s)", context);
    }
    s_sd_io_fail_active = true;
    update_logo_warning_display();
}

/* 2026-09-11(사용자 지시 — "포맷 후에도 정상이 아니면 역시 정상으로 돌리면 안되고") —
 * 재연결/포맷 API가 ESP_OK를 반환해도 그대로 믿지 않고, 가벼운 실제 읽기 한 번으로 카드가
 * 진짜 정상인지 검증. stats_store_get_count()는 fopen만 해보는 제일 가벼운 읽기라 이
 * 용도에 적합 — 실패하면 stats_store_had_io_error()가 true로 남음 */
static bool sd_verify_healthy(void)
{
    /* 2026-09-26 — stats_store_get_count()는 이제 RAM 색인만 봐서(I/O 없음) 검증이 안 됨 —
     * 실제 I/O를 하는 전용 probe로 교체 */
    stats_store_probe_io();
    if (stats_store_had_io_error()) return false;
    /* 2026-10-21(C4 — 읽기 한 번만으론 FAT1/FAT2가 30섹터 다른 카드도 통과했음) — FAT 두 벌이 같아야 정상 */
    return sd_health_fat_ok();
}

/* 2026-09-11(에러목록 팝업 행별 재설계 — "지우기" 버튼, s_error_active/s_warn_active를
 * 더 이상 한번 서면 안 지워지는 래치가 아니라 이력 유무로 매번 다시 계산) — 지우기 버튼이나
 * SD 검증-후-지우기 둘 다 이걸 거쳐서 상태아이콘을 갱신함 */
static void sync_error_warn_active_from_history(void)
{
    int err_codes[UI_ERR_HISTORY_CAP];
    s_error_active = ui_log_get_error_history(err_codes, UI_ERR_HISTORY_CAP) > 0;
    int warn_codes[UI_WARN_HISTORY_CAP];
    s_warn_active = ui_log_get_warn_history(warn_codes, UI_WARN_HISTORY_CAP) > 0;
    update_logo_warning_display();
}

/* 2026-09-11 — 재연결/포맷이 실제로 카드를 되살렸을 때만 호출(위 검증 통과 시). 5008/5009
 * 둘 다 이력에서 제거(사용자 지시: "SD는 검증 후 지워야 해") — 어느 쪽 버튼으로
 * 고쳤든 카드가 검증됐다면 둘 다 더 이상 사실이 아니므로. 다른 에러가 이미 있으면
 * sync_error_warn_active_from_history()가 그건 그대로 반영해 아이콘은 계속 빨강으로 남음
 * (사용자 지시: "다른 에러가 있다면 정상으로 돌리면 안되고") */
static void clear_sd_io_fail(void)
{
    sd_health_clear();   /* 2026-10-14(SD 개선 1단계) — 검증을 통과했으니 SD 쓰기 다시 허용 */
    s_sd_io_fail_active = false;
    ui_log_clear_one_error(UI_ERR_SD_MOUNT_FAILED);
    ui_log_clear_one_error(UI_ERR_SD_IO_FAIL);
    sync_error_warn_active_from_history();
}

/* 2026-11-22(사용자 승인) — 포맷이 A·B를 새로 만들므로, 포맷·검증 성공 뒤 듀얼로 인식되고 두 볼륨을 다 쓰면 SD 볼륨
 * 경고 6004(한 벌)·6005(메꿈)·6006(한 쪽 못 씀)도 더 이상 사실이 아님 — 예전엔 5008/5009만 지워서 듀얼이 된 뒤에도
 * 6004가 남았음(새 콘 첫 포맷 때 발견) */
static void clear_sd_vol_warns_if_dual(void)
{
    if (!sd_guard_vol_usable(0) || !sd_guard_vol_usable(1)) return;
    ui_log_clear_one_warn(UI_WARN_SD_NOT_DUAL);
    ui_log_clear_one_warn(UI_WARN_SD_VOL_REPAIRED);
    ui_log_clear_one_warn(UI_WARN_SD_VOL_FAILED);
    sync_error_warn_active_from_history();
}

/* 2026-09-11(사용자 지시 — "SD: 뒤에 붙는 정상일 때 문구/에러일 때 써지는 문구들이 다
 * 하나의 함수에서 파라메터에 의해 검정/빨강으로 표시되게 만들어야 잘하는 거야") — 이전엔
 * 이 "SD: <내용>" 조합을 여러 곳에 따로 하드코딩해서 제목도 "Storage"/"SD:"로 갈렸었음.
 * is_error만으로 색 결정, 제목("SD:")은 항상 고정 — 라벨에 lv_label_set_recolor()가 켜져
 * 있어야 함(생성부 참고, 이걸 빠뜨려서 "#ff0000 ..."이 그대로 문자로 찍혔던 전례 있음) */
static void set_storage_label_text(const char *detail, bool is_error)
{
    if (is_error) {
        lv_label_set_text_fmt(s_storage_status_label, "SD: #ff0000 %s#", detail);
    } else {
        lv_label_set_text_fmt(s_storage_status_label, "SD: %s", detail);
    }
}

/* 2026-10-01(할 일 T) — storage_mgr의 영역 표와 같은 순서의 화면 이름. 영역을 더하면 여기도 한 줄 */
static const ui_str_id_t s_storage_area_name[STORAGE_AREA_COUNT] = {
    [STORAGE_AREA_PICTURE] = STR_LABEL_PICTURE,
    [STORAGE_AREA_MEASURE] = STR_LABEL_MEASURE_SHORT,
};

/* 2026-10-15(사용자 지시 — 단위는 제목 "[MB]"에만) — 바이트를 MB 소수 한 자리 숫자로(%f 안 씀 — 정수 십분의 일) */
static void fmt_size(char *buf, size_t n, uint32_t bytes)
{
    uint32_t t = (uint32_t)(((uint64_t)bytes * 10u + 512u * 1024u) / (1024u * 1024u));
    snprintf(buf, n, "%u.%u", (unsigned)(t / 10u), (unsigned)(t % 10u));
}

/* 2026-10-15(사용자 지시, 개발·시험용) — Summary "플래시:" 줄. flash_usage가 60초마다 계산해 둔 값을 복사만 함 */
static void refresh_flash_usage_label(void)
{
    static uint32_t s_shown_seq = 0;
    if (!s_flash_usage_label) return;
    flash_usage_t u;
    flash_usage_get(&u);
    if (!u.valid || u.seq == s_shown_seq) return;
    s_shown_seq = u.seq;
    char a[7][16];
    fmt_size(a[0], sizeof(a[0]), u.app_used);
    fmt_size(a[1], sizeof(a[1]), u.app_size);
    fmt_size(a[2], sizeof(a[2]), u.fs_used);
    fmt_size(a[3], sizeof(a[3]), u.fs_size);
    fmt_size(a[4], sizeof(a[4]), u.fs_stats);
    fmt_size(a[5], sizeof(a[5]), u.fs_used > u.fs_stats ? u.fs_used - u.fs_stats : 0);
    fmt_size(a[6], sizeof(a[6]), u.fs_size > u.fs_used ? u.fs_size - u.fs_used : 0);
    char detail[160];
    snprintf(detail, sizeof(detail), ui_str(STR_FMT_FLASH_USAGE), a[0], a[1], a[2], a[3], a[4], a[5], a[6]);
    lv_label_set_text_fmt(s_flash_usage_label, "%s: %s", ui_str(STR_LABEL_FLASH), detail);
}

static void refresh_storage_status_label(void)
{
    if (!s_storage_status_label) return;

    /* 2026-09-11(사용자 지시 — "에러 시에는 용량이나 사용량을 표기할 수 없잖아. 그냥
     * 지금처럼 에러로만 표기하고, 상태버튼을 눌러서 조치하라고 문구 표시") — 라벨 자체는
     * 더 이상 탭 대상이 아님(조치는 상태아이콘 쪽으로 일원화), 문구도 그에 맞게 안내 */
    sd_eject_icon_update();   /* 2026-10-23 — 웹 API로 꺼낸 경우도 아이콘에 반영 */
    if (sd_storage_is_ejected()) {
        set_storage_label_text(ui_str(STR_STATUS_SD_EJECTED), false);
        return;
    }
    if (s_sd_io_fail_active) {
        set_storage_label_text(ui_str(STR_STATUS_SD_IO_ERROR_MSG), true);
        return;
    }
    if (!sd_storage_is_mounted()) {
        /* 미마운트도 5008(UI_ERR_SD_MOUNT_FAILED)로 이어지는 에러 상태라 빨간색 처리 */
        set_storage_label_text(ui_str(STR_STATUS_SD_UNMOUNTED), true);
        return;
    }

    /* 2026-09-26(재설계 — 실측: 예전엔 여기서 사진 폴더 스캔 약 765ms + 정리 약 2055ms가 LVGL
     * 태스크를 5초마다 약 3초씩 멈춤) — 이제 사용량/빈 공간은 파일처리 태스크(storage_mgr)가
     * RAM에 들고 있는 값을 복사만 함(SD I/O 없음). 정리도 여기서 안 함 — 저장/삭제 직후
     * storage_mgr가 판단하고, 안내 팝업만 refresh_dashboard()가 띄움 */
    storage_mgr_snapshot_t snap;
    storage_mgr_get_snapshot(&snap);
    if (!snap.valid || snap.sd_total == 0) {
        lv_label_set_text(s_storage_status_label, "");  /* 재스캔 중(부팅/재연결 직후 잠깐) */
        return;
    }
    /* 2026-09-10(임시 진단 — "지금 1주일치가 아니지, 몇시간 정도일 뿐이야" 정확한
     * 수치 확인용, 확인 후 제거). 2026-10-02 — D일 때만 계산(할 일 K) */
    if (memdiag_enabled()) {
        uint64_t recs = snap.area[STORAGE_AREA_MEASURE].used / sizeof(stats_record_t);
        double hours = (double)recs / 4.0 * 30.0 / 3600.0;
        ESP_LOGD(TAG, "MEMDIAG stats_store: used=%llu bytes records=%llu (~%.2fh, assuming 30s/4ch)",
                 (unsigned long long)snap.area[STORAGE_AREA_MEASURE].used, (unsigned long long)recs, hours);
    }

    /* 2026-09-11(사용자 지시 — 제목을 "SD:"로 통일) — 예전엔 이 정상상태 문구만 자체
     * 제목("Storage")을 갖고 있었음(STR_LABEL_STORAGE). 이제 set_storage_label_text()가
     * 항상 "SD:"를 붙이므로, 여기선 그 뒤에 올 상세 내용만 만듦.
     * 2026-10-01(사용자 설계 — 할 일 T) — 영역 표(storage_mgr)를 따라 "이름 사용%(여유MB)"를 이어 붙이고 끝에 Total.
     * 각 %는 자기 예산 대비, Total은 영역들의 합(영역 밖 파일은 안 셈). 여유는 실제 SD 빈 공간을 넘지 않음 */
    char detail[160];
    int len = snprintf(detail, sizeof(detail), "%s", ui_str(STR_LABEL_STORAGE_LEGEND));
    for (int a = 0; a <= STORAGE_AREA_COUNT && len < (int)sizeof(detail); a++) {
        const storage_area_usage_t *u = (a < STORAGE_AREA_COUNT) ? &snap.area[a] : &snap.total;
        ui_str_id_t name = (a < STORAGE_AREA_COUNT) ? s_storage_area_name[a] : STR_LABEL_TOTAL;
        unsigned pct = u->budget ? (unsigned)(u->used * 100 / u->budget) : 0;
        len += snprintf(detail + len, sizeof(detail) - len, "%s%s %u(%u)", a == 0 ? " " : " / ", ui_str(name), pct,
                        (unsigned)(u->remain / (1024 * 1024)));
    }
    set_storage_label_text(detail, false);
}

/* stats_store 읽기 함수가 stats_store_had_io_error()로 진짜 I/O 실패(단순 "데이터 없음"이
 * 아니라 fopen 등 자체가 실패)를 알려왔을 때 통계탭 회로차단기(refresh_stats_page)가 호출 */
static void report_sd_io_fail(const char *context)
{
    mark_sd_io_fail(context);
    refresh_storage_status_label();
}

/* 단순 안내(버튼 1개) 공용 — show_storage_cleanup_popup과 동일 구조지만 포맷 인자 없이
 * 완성된 문자열 그대로 표시(재연결/포맷 결과 안내용) */
/* kind(2026-09-18 컨벤션) — 통보(알림 구조, 실제 선택이 아님)라 버튼은 항상 Close 하나뿐.
 * 색상만 성공/정보(NORMAL)와 실패/경고(WARNING)로 갈림 — Windows 알림처럼 색은 다양해도
 * 버튼구조는 동일 */
static void show_alert_popup(const char *message, modal_kind_t kind)
{
    lv_obj_t *box = create_modal();
    create_modal_title(box, kind == MODAL_KIND_WARNING ? STR_TITLE_WARNING : STR_TITLE_NOTICE, kind);

    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text(msg, message);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CLOSE, cb_modal_close, NULL);
}

/* ════════════════════════════════════════════════════════════
 * 2026-11-23(사용자 결정 — PIN 잠금) — 콘 화면 잠금과 웹 로그인이 같은 PIN(숫자 4자리, web_auth).
 *  - 처음 켤 때(PIN 없음): PIN 등록 화면(취소 없음, 두 번 입력, 반드시 기억하라는 경고). 등록 전엔 웹이 열리지 않음
 *  - 자동 잠금: 설정 시스템 그룹의 분(0=안 잠금)만큼 터치가 없으면 잠금(화면 자동 꺼짐과 같은 이벤트 방식)
 *  - 수동 잠금: 상단바 자물쇠 아이콘
 *  - 잠긴 동안: 화면은 그대로 보이고(투명 막) 터치만 막음. 누르면 PIN 입력판, 맞으면 풀림. 5번 틀리면 1분 막음
 *  - 부팅: PIN이 있고 자동 잠금이 켜져 있으면 잠긴 채로 시작(정전 뒤 다시 켜진 경우)
 *  - PIN 바꾸기(설정 PIN 행): 지금 PIN 확인 → 새 PIN 두 번
 * 막·입력판은 맨 위 레이어(팝업들보다 위). 웹 잠금 화면보다 위, 복원 잠금·깨우기 막보다 아래
 * ════════════════════════════════════════════════════════════ */
typedef enum {
    PIN_MODE_NONE,           /* 입력판 없음(잠겼으면 안내만) */
    PIN_MODE_UNLOCK,
    PIN_MODE_SETUP,
    PIN_MODE_SETUP_CONFIRM,
    PIN_MODE_CHANGE_CUR,
    PIN_MODE_CHANGE_NEW,
    PIN_MODE_CHANGE_CONFIRM,
    PIN_MODE_RECOVER,        /* 2026-11-23 — 복구 키 8자리(잠금 풀기 입력판의 "PIN을 잊으셨나요?") */
} pin_mode_t;

#define PIN_LEN             4
#define PIN_FAIL_LIMIT      5
#define PIN_BLOCK_MS        60000U

static const uint32_t s_auto_lock_values[] = { 0, 1, 5, 10, 30 };   /* STR_OPT_AUTO_LOCK_LIST와 같은 순서 */

static bool        s_pin_locked = false;
static pin_mode_t  s_pin_mode = PIN_MODE_NONE;
static char        s_pin_buf[WEB_AUTH_RECOVERY_LEN + 1];   /* PIN 4자리 또는 복구 키 8자리 */
static char        s_pin_first[PIN_LEN + 1];
static uint8_t     s_pin_fails = 0;
static uint32_t    s_pin_block_start = 0;
static bool        s_pin_blocked = false;
static lv_obj_t   *s_pin_overlay = NULL;    /* 맨 위 레이어 투명 막(터치 막음) */
static lv_obj_t   *s_pin_hint = NULL;       /* 잠금 화면 내용(자물쇠·시각·날짜·안내) — 입력판이 열리면 숨김 */
static lv_obj_t   *s_pin_hint_label = NULL;
static lv_obj_t   *s_pin_clock = NULL;      /* 잠금 화면 시각 HH:MM — refresh_clock이 갱신 */
static lv_obj_t   *s_pin_date = NULL;
static lv_obj_t   *s_pin_box = NULL;        /* 입력판 */
static lv_obj_t   *s_pin_title = NULL;
static lv_obj_t   *s_pin_info = NULL;
static lv_obj_t   *s_pin_dots = NULL;
static lv_obj_t   *s_pin_msg = NULL;
static lv_obj_t   *s_pin_btnm = NULL;
static lv_obj_t   *s_pin_forgot_btn = NULL; /* 2026-11-23 — 잠금 풀기 때만 보임 */
static lv_timer_t *s_auto_lock_timer = NULL;

/* 지금 모드에서 받을 자리 수 */
static size_t pin_cur_len(void)
{
    return s_pin_mode == PIN_MODE_RECOVER ? WEB_AUTH_RECOVERY_LEN : PIN_LEN;
}

static const char *s_pin_btnm_map[] = { "1", "2", "3", "\n", "4", "5", "6", "\n", "7", "8", "9", "\n",
                                        LV_SYMBOL_CLOSE, "0", LV_SYMBOL_BACKSPACE, "" };
#define PIN_BTN_CANCEL      9
#define PIN_BTN_BACKSPACE   11

static void pin_restack(void)
{
    if (!s_pin_overlay || lv_obj_has_flag(s_pin_overlay, LV_OBJ_FLAG_HIDDEN)) return;
    lv_obj_move_foreground(s_pin_overlay);
    if (s_restore_lock_overlay && !lv_obj_has_flag(s_restore_lock_overlay, LV_OBJ_FLAG_HIDDEN)) lv_obj_move_foreground(s_restore_lock_overlay);
    if (s_screen_wake_overlay) lv_obj_move_foreground(s_screen_wake_overlay);
}

static void pin_update_dots(void)
{
    if (!s_pin_dots) return;
    char t[WEB_AUTH_RECOVERY_LEN * 4 + 1];
    size_t n = strlen(s_pin_buf), o = 0, len = pin_cur_len();
    for (size_t i = 0; i < len; i++) {
        const char *g = i < n ? LV_SYMBOL_BULLET : "-";
        if (i) t[o++] = ' ';
        size_t gl = strlen(g);
        memcpy(t + o, g, gl);
        o += gl;
    }
    t[o] = '\0';
    lv_label_set_text(s_pin_dots, t);
}

static void pin_set_msg(ui_str_id_t id)
{
    if (s_pin_msg) lv_label_set_text(s_pin_msg, id == STR_COUNT ? "" : ui_str(id));
}

/* 복구 키를 너무 많이 틀려 기다리는 중이면 남은 분을 보이고 true */
static bool pin_recover_show_wait(void)
{
    int w = web_auth_recovery_wait_s();
    if (w <= 0) return false;
    if (s_pin_msg) lv_label_set_text_fmt(s_pin_msg, ui_str(STR_FMT_PIN_RECOVER_WAIT), (w + 59) / 60);
    return true;
}

/* 모드에 맞춰 제목·안내·취소 키를 바꾸고 입력을 비움 */
static void pin_enter_mode(pin_mode_t mode)
{
    s_pin_mode = mode;
    memset(s_pin_buf, 0, sizeof(s_pin_buf));
    if (!s_pin_box) return;
    ui_str_id_t title = STR_PIN_TITLE_UNLOCK;
    switch (mode) {
        case PIN_MODE_SETUP:          title = STR_PIN_TITLE_SETUP; break;
        case PIN_MODE_SETUP_CONFIRM:
        case PIN_MODE_CHANGE_CONFIRM: title = STR_PIN_TITLE_CONFIRM; break;
        case PIN_MODE_CHANGE_CUR:     title = STR_PIN_TITLE_CURRENT; break;
        case PIN_MODE_CHANGE_NEW:     title = STR_PIN_TITLE_NEW; break;
        case PIN_MODE_RECOVER:        title = STR_PIN_TITLE_RECOVER; break;
        default: break;
    }
    lv_label_set_text(s_pin_title, ui_str(title));
    bool warn = (mode == PIN_MODE_SETUP || mode == PIN_MODE_SETUP_CONFIRM || mode == PIN_MODE_CHANGE_NEW || mode == PIN_MODE_CHANGE_CONFIRM);
    bool info = warn || mode == PIN_MODE_RECOVER;
    lv_label_set_text(s_pin_info, warn ? ui_str(STR_PIN_SETUP_WARN) : mode == PIN_MODE_RECOVER ? ui_str(STR_PIN_RECOVER_INFO) : "");
    if (info) lv_obj_remove_flag(s_pin_info, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_pin_info, LV_OBJ_FLAG_HIDDEN);
    /* 11-23 — "PIN을 잊으셨나요?"는 잠금 풀기 때만 */
    if (s_pin_forgot_btn) {
        if (mode == PIN_MODE_UNLOCK) lv_obj_remove_flag(s_pin_forgot_btn, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_pin_forgot_btn, LV_OBJ_FLAG_HIDDEN);
    }
    /* 취소 키 — 바꾸기·잠금 풀기에만(처음 등록은 반드시 끝내야 함). 잠금 풀기 취소 = 입력판 닫고 잠긴 화면으로 */
    bool can_cancel = !(mode == PIN_MODE_SETUP || mode == PIN_MODE_SETUP_CONFIRM);
    if (can_cancel) lv_buttonmatrix_clear_button_ctrl(s_pin_btnm, PIN_BTN_CANCEL, LV_BUTTONMATRIX_CTRL_HIDDEN);
    else lv_buttonmatrix_set_button_ctrl(s_pin_btnm, PIN_BTN_CANCEL, LV_BUTTONMATRIX_CTRL_HIDDEN);
    pin_update_dots();
}

static void pin_close_box(void)
{
    if (s_pin_box) {
        lv_obj_delete(s_pin_box);
        s_pin_box = NULL;
        s_pin_title = s_pin_info = s_pin_dots = s_pin_msg = s_pin_btnm = s_pin_forgot_btn = NULL;
    }
    s_pin_mode = PIN_MODE_NONE;
    memset(s_pin_buf, 0, sizeof(s_pin_buf));
    memset(s_pin_first, 0, sizeof(s_pin_first));
}

/* 잠금 화면 시각·날짜 — 잠금 화면이 보일 때만 바꿈(refresh_clock 타이머가 부름) */
static void pin_face_refresh_clock(void)
{
    if (!s_pin_clock || !s_pin_locked) return;
    time_t now = time(NULL);
    struct tm tm_buf;
    localtime_r(&now, &tm_buf);
    char b[24];
    strftime(b, sizeof(b), "%H:%M", &tm_buf);
    if (strcmp(lv_label_get_text(s_pin_clock), b) != 0) lv_label_set_text(s_pin_clock, b);
    strftime(b, sizeof(b), "%Y-%m-%d", &tm_buf);
    if (strcmp(lv_label_get_text(s_pin_date), b) != 0) lv_label_set_text(s_pin_date, b);
}

/* 막을 보이거나 숨김 — 잠겼거나 입력판이 있으면 보임 */
static void pin_overlay_refresh(void)
{
    if (!s_pin_overlay) return;
    bool show = s_pin_locked || s_pin_box;
    if (!show) {
        lv_obj_add_flag(s_pin_overlay, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    lv_label_set_text(s_pin_hint_label, ui_str(STR_LOCKED_HINT));   /* 언어가 바뀌었을 수 있어 */
    pin_face_refresh_clock();
    if (s_pin_locked && !s_pin_box) lv_obj_remove_flag(s_pin_hint, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_pin_hint, LV_OBJ_FLAG_HIDDEN);
    /* 2026-11-23(사용자 결정 — "2번", 불투명 잠금 화면) — 잠겼거나 처음 등록 중이면 검은 화면으로 아래를 가림.
     * 설정에서 PIN 바꾸기(잠기지 않음)만 투명 그대로 */
    bool cover = s_pin_locked || s_pin_mode == PIN_MODE_SETUP || s_pin_mode == PIN_MODE_SETUP_CONFIRM;
    lv_obj_set_style_bg_opa(s_pin_overlay, cover ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_remove_flag(s_pin_overlay, LV_OBJ_FLAG_HIDDEN);
    pin_restack();
}

static void pin_restart_auto_timer(void)
{
    if (!s_auto_lock_timer) return;
    uint8_t min = device_config_get_auto_lock_min();
    if (min == 0 || !web_auth_enabled()) {
        lv_timer_pause(s_auto_lock_timer);
        return;
    }
    lv_timer_set_period(s_auto_lock_timer, (uint32_t)min * 60000U);
    lv_timer_reset(s_auto_lock_timer);
    lv_timer_resume(s_auto_lock_timer);
}

static void pin_lock_engage(void)
{
    if (!web_auth_enabled() || !s_pin_overlay) return;
    /* 처음 등록 중이면 그대로(등록이 먼저) */
    if (s_pin_mode == PIN_MODE_SETUP || s_pin_mode == PIN_MODE_SETUP_CONFIRM) return;
    pin_close_box();   /* PIN 바꾸기 중이었으면 버림 */
    if (!s_pin_locked) ESP_LOGI(TAG, "Screen locked");
    s_pin_locked = true;
    pin_overlay_refresh();
}

static void pin_unlock(void)
{
    s_pin_locked = false;
    s_pin_fails = 0;
    pin_close_box();
    pin_overlay_refresh();
    pin_restart_auto_timer();
    ESP_LOGI(TAG, "Screen unlocked");
}

static bool pin_check_blocked(void)
{
    if (s_pin_blocked && lv_tick_elaps(s_pin_block_start) >= PIN_BLOCK_MS) s_pin_blocked = false;
    return s_pin_blocked;
}

static void pin_wrong(void)
{
    memset(s_pin_buf, 0, sizeof(s_pin_buf));
    pin_update_dots();
    if (++s_pin_fails >= PIN_FAIL_LIMIT) {
        s_pin_fails = 0;
        s_pin_blocked = true;
        s_pin_block_start = lv_tick_get();
        ESP_LOGW(TAG, "PIN wrong %d times - blocked %us", PIN_FAIL_LIMIT, (unsigned)(PIN_BLOCK_MS / 1000));
        pin_set_msg(STR_PIN_WAIT);
    } else {
        pin_set_msg(STR_PIN_WRONG);
    }
}

static void pin_refresh_settings_state(void)
{
    if (s_pin_state_label) lv_label_set_text(s_pin_state_label, web_auth_enabled() ? ui_str(STR_PIN_STATE_SET) : "-");
}

/* 자리가 다 들어왔을 때(PIN 4, 복구 키 8) */
static void pin_complete(void)
{
    switch (s_pin_mode) {
        case PIN_MODE_RECOVER:
            switch (web_auth_recovery_try(s_pin_buf)) {
                case WEB_AUTH_RECOVERY_OK:
                    /* PIN·웹 로그인을 지웠음 — 잠금을 풀고 처음 등록(불투명 막, 취소 없음) */
                    s_pin_locked = false;
                    s_pin_fails = 0;
                    s_pin_blocked = false;
                    pin_enter_mode(PIN_MODE_SETUP);
                    pin_set_msg(STR_PIN_RECOVER_DONE);
                    pin_overlay_refresh();
                    pin_restart_auto_timer();
                    pin_refresh_settings_state();
                    break;
                case WEB_AUTH_RECOVERY_NONE:
                    pin_set_msg(STR_PIN_RECOVER_NONE);
                    memset(s_pin_buf, 0, sizeof(s_pin_buf));
                    pin_update_dots();
                    break;
                default:   /* 틀림·기다림 */
                    memset(s_pin_buf, 0, sizeof(s_pin_buf));
                    pin_update_dots();
                    if (!pin_recover_show_wait()) pin_set_msg(STR_PIN_RECOVER_WRONG);
                    break;
            }
            break;
        case PIN_MODE_UNLOCK:
            if (web_auth_verify_pin_local(s_pin_buf)) pin_unlock();
            else pin_wrong();
            break;
        case PIN_MODE_CHANGE_CUR:
            if (web_auth_verify_pin_local(s_pin_buf)) { s_pin_fails = 0; pin_set_msg(STR_COUNT); pin_enter_mode(PIN_MODE_CHANGE_NEW); }
            else pin_wrong();
            break;
        case PIN_MODE_SETUP:
        case PIN_MODE_CHANGE_NEW:
            memcpy(s_pin_first, s_pin_buf, sizeof(s_pin_first));
            pin_set_msg(STR_COUNT);
            pin_enter_mode(s_pin_mode == PIN_MODE_SETUP ? PIN_MODE_SETUP_CONFIRM : PIN_MODE_CHANGE_CONFIRM);
            break;
        case PIN_MODE_SETUP_CONFIRM:
        case PIN_MODE_CHANGE_CONFIRM: {
            bool setup = (s_pin_mode == PIN_MODE_SETUP_CONFIRM);
            if (strcmp(s_pin_first, s_pin_buf) != 0) {
                memset(s_pin_first, 0, sizeof(s_pin_first));
                pin_set_msg(STR_PIN_MISMATCH);
                pin_enter_mode(setup ? PIN_MODE_SETUP : PIN_MODE_CHANGE_NEW);
                break;
            }
            if (!web_auth_set_pin_local(s_pin_buf)) {
                memset(s_pin_first, 0, sizeof(s_pin_first));
                pin_set_msg(STR_PIN_SAVE_FAIL);
                pin_enter_mode(setup ? PIN_MODE_SETUP : PIN_MODE_CHANGE_NEW);
                break;
            }
            pin_close_box();
            s_pin_locked = false;
            pin_overlay_refresh();
            pin_restart_auto_timer();
            pin_refresh_settings_state();
            show_alert_popup(ui_str(setup ? STR_MSG_PIN_SET : STR_MSG_PIN_CHANGED), MODAL_KIND_NORMAL);
            break;
        }
        default:
            break;
    }
}

static void cb_pin_btnm(lv_event_t *e)
{
    lv_obj_t *m = lv_event_get_target(e);
    uint32_t id = lv_buttonmatrix_get_selected_button(m);
    if (id == LV_BUTTONMATRIX_BUTTON_NONE) return;
    if (id == PIN_BTN_CANCEL) {
        pin_close_box();
        pin_overlay_refresh();
        return;
    }
    size_t n = strlen(s_pin_buf);
    if (id == PIN_BTN_BACKSPACE) {
        if (n) s_pin_buf[n - 1] = '\0';
        pin_update_dots();
        return;
    }
    const char *t = lv_buttonmatrix_get_button_text(m, id);
    if (!t || t[0] < '0' || t[0] > '9' || n >= pin_cur_len()) return;
    if (s_pin_mode == PIN_MODE_RECOVER && pin_recover_show_wait()) return;   /* 11-23 — 복구 키는 기다리는 동안 받지 않음 */
    bool checks = (s_pin_mode == PIN_MODE_UNLOCK || s_pin_mode == PIN_MODE_CHANGE_CUR);
    if (checks && pin_check_blocked()) {   /* 막힌 동안은 받지 않음 */
        pin_set_msg(STR_PIN_WAIT);
        return;
    }
    if (n == 0) pin_set_msg(STR_COUNT);
    s_pin_buf[n] = t[0];
    s_pin_buf[n + 1] = '\0';
    pin_update_dots();
    if (n + 1 == pin_cur_len()) pin_complete();
}

/* 2026-11-23(사용자 결정) — "PIN을 잊으셨나요?" → 복구 키 8자리 */
static void cb_pin_forgot(lv_event_t *e)
{
    (void)e;
    if (!web_auth_recovery_present()) { pin_set_msg(STR_PIN_RECOVER_NONE); return; }
    pin_set_msg(STR_COUNT);
    pin_enter_mode(PIN_MODE_RECOVER);
    pin_recover_show_wait();
}

/* 입력판 — 왼쪽: 제목·안내·입력 칸·메시지, 오른쪽: 숫자 키(Montserrat — 숫자·기호 글리프) */
static void pin_open_box(pin_mode_t mode)
{
    if (!s_pin_overlay) return;
    if (s_pin_box) pin_close_box();
    s_pin_box = lv_obj_create(s_pin_overlay);
    lv_obj_set_size(s_pin_box, LV_PCT(90), LV_SIZE_CONTENT);
    lv_obj_center(s_pin_box);
    lv_obj_set_flex_flow(s_pin_box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_pin_box, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_remove_flag(s_pin_box, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *left = lv_obj_create(s_pin_box);
    lv_obj_remove_style_all(left);
    lv_obj_set_size(left, LV_PCT(48), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(left, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(left, 14, 0);

    s_pin_title = lv_label_create(left);
    lv_obj_set_width(s_pin_title, LV_PCT(100));
    lv_label_set_long_mode(s_pin_title, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_pin_title, ui_font_get(UI_FONT_SIZE_24), 0);

    s_pin_info = lv_label_create(left);
    lv_obj_set_width(s_pin_info, LV_PCT(100));
    lv_label_set_long_mode(s_pin_info, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_pin_info, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(s_pin_info, lv_palette_main(LV_PALETTE_ORANGE), 0);

    s_pin_dots = lv_label_create(left);
    lv_obj_set_style_text_font(s_pin_dots, &lv_font_montserrat_30, 0);

    s_pin_msg = lv_label_create(left);
    lv_obj_set_width(s_pin_msg, LV_PCT(100));
    lv_label_set_long_mode(s_pin_msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_pin_msg, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(s_pin_msg, lv_palette_main(LV_PALETTE_RED), 0);
    lv_label_set_text(s_pin_msg, "");

    s_pin_forgot_btn = lv_button_create(left);   /* 11-23 — 잠금 풀기 때만 보임(pin_enter_mode) */
    lv_obj_add_event_cb(s_pin_forgot_btn, cb_pin_forgot, LV_EVENT_CLICKED, NULL);
    lv_obj_t *forgot_lbl = lv_label_create(s_pin_forgot_btn);
    lv_label_set_text(forgot_lbl, ui_str(STR_PIN_FORGOT));
    lv_obj_set_style_text_font(forgot_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_pin_btnm = lv_buttonmatrix_create(s_pin_box);
    lv_buttonmatrix_set_map(s_pin_btnm, s_pin_btnm_map);
    lv_obj_set_size(s_pin_btnm, 300, 280);
    lv_obj_set_style_text_font(s_pin_btnm, &lv_font_montserrat_30, 0);
    lv_obj_add_event_cb(s_pin_btnm, cb_pin_btnm, LV_EVENT_VALUE_CHANGED, NULL);

    pin_enter_mode(mode);
    pin_overlay_refresh();
}

/* 막 자체를 누름(입력판 바깥) — 잠겼으면 입력판을 엶 */
static void cb_pin_overlay_click(lv_event_t *e)
{
    if (lv_event_get_target(e) != s_pin_overlay) return;
    if (s_pin_locked && !s_pin_box) pin_open_box(PIN_MODE_UNLOCK);
}

static void cb_auto_lock_timer(lv_timer_t *t)
{
    lv_timer_pause(t);
    pin_lock_engage();
}

static void cb_lock_icon(lv_event_t *e)
{
    (void)e;
    pin_lock_engage();
}

static void cb_pin_change_btn(lv_event_t *e)
{
    (void)e;
    if (!web_auth_enabled()) return;
    pin_open_box(PIN_MODE_CHANGE_CUR);
}


static void cb_auto_lock_changed(lv_event_t *e)
{
    (void)e;
    uint16_t idx = lv_dropdown_get_selected(s_auto_lock_dd);
    uint32_t min = (idx < (sizeof(s_auto_lock_values) / sizeof(s_auto_lock_values[0]))) ? s_auto_lock_values[idx] : 0;
    device_config_set_auto_lock_min((uint8_t)min);
    pin_restart_auto_timer();
}

/* 터치마다(screen_power_init이 건 입력 이벤트) — 자동 잠금 타이머 다시 시작 */
static void pin_touch_activity(void)
{
    if (!s_pin_locked) pin_restart_auto_timer();
}

/* ui_init 끝에서 한 번(screen_power_init 뒤) */
static void pin_lock_init(void)
{
    s_pin_overlay = lv_obj_create(lv_layer_top());
    lv_obj_remove_style_all(s_pin_overlay);   /* 완전 투명 — 합성 레이어 버퍼가 필요 없음(create_modal 주석) */
    lv_obj_set_size(s_pin_overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_add_flag(s_pin_overlay, LV_OBJ_FLAG_CLICKABLE);   /* 아래 화면 터치 막음 */
    lv_obj_remove_flag(s_pin_overlay, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(s_pin_overlay, cb_pin_overlay_click, LV_EVENT_CLICKED, NULL);

    lv_obj_set_style_bg_color(s_pin_overlay, lv_color_black(), 0);   /* 불투명 여부는 pin_overlay_refresh가 정함 */
    lv_obj_set_style_bg_opa(s_pin_overlay, LV_OPA_TRANSP, 0);

    /* 2026-11-23(사용자 결정 — 불투명 잠금 화면) — 가운데 자물쇠·시각·날짜, 아래 안내. 누르면 막이 받아 입력판을 엶 */
    s_pin_hint = lv_obj_create(s_pin_overlay);
    lv_obj_remove_style_all(s_pin_hint);
    lv_obj_set_size(s_pin_hint, LV_PCT(100), LV_PCT(100));
    lv_obj_set_flex_flow(s_pin_hint, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_pin_hint, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(s_pin_hint, 18, 0);
    lv_obj_remove_flag(s_pin_hint, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_pin_hint, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *big_lock = create_lock_icon(s_pin_hint, lv_color_white());
    lv_obj_remove_flag(big_lock, LV_OBJ_FLAG_CLICKABLE);   /* 잠금 화면 자물쇠는 그림만 */
    s_pin_clock = lv_label_create(s_pin_hint);
    lv_obj_set_style_text_font(s_pin_clock, &lv_font_montserrat_30, 0);
    lv_obj_set_style_text_color(s_pin_clock, lv_color_white(), 0);
    lv_label_set_text(s_pin_clock, "");
    s_pin_date = lv_label_create(s_pin_hint);
    lv_obj_set_style_text_font(s_pin_date, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(s_pin_date, lv_palette_lighten(LV_PALETTE_GREY, 1), 0);
    lv_label_set_text(s_pin_date, "");
    s_pin_hint_label = lv_label_create(s_pin_hint);
    lv_obj_set_style_text_font(s_pin_hint_label, ui_font_get(UI_FONT_SIZE_24), 0);
    lv_obj_set_style_text_color(s_pin_hint_label, lv_color_white(), 0);
    lv_obj_set_style_pad_top(s_pin_hint_label, 30, 0);
    lv_obj_add_flag(s_pin_overlay, LV_OBJ_FLAG_HIDDEN);

    s_auto_lock_timer = lv_timer_create(cb_auto_lock_timer, 60000, NULL);
    lv_timer_pause(s_auto_lock_timer);

    if (!web_auth_enabled()) {
        ESP_LOGW(TAG, "No PIN - asking for PIN setup");
        pin_open_box(PIN_MODE_SETUP);
    } else if (device_config_get_auto_lock_min() > 0) {
        pin_lock_engage();
    } else {
        pin_restart_auto_timer();
    }
}

/* 상단바 자물쇠 아이콘(Montserrat 기호에 자물쇠가 없어 도형 두 개로 그림) */
static lv_obj_t *create_lock_icon(lv_obj_t *parent, lv_color_t color)
{
    lv_obj_t *icon = lv_obj_create(parent);
    lv_obj_remove_style_all(icon);
    lv_obj_set_size(icon, 36, 36);
    lv_obj_add_flag(icon, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(icon, 10);
    lv_obj_add_event_cb(icon, cb_lock_icon, LV_EVENT_CLICKED, NULL);

    lv_obj_t *shackle = lv_obj_create(icon);
    lv_obj_remove_style_all(shackle);
    lv_obj_set_size(shackle, 14, 16);
    lv_obj_align(shackle, LV_ALIGN_TOP_MID, 0, 4);
    lv_obj_set_style_border_width(shackle, 3, 0);
    lv_obj_set_style_border_color(shackle, color, 0);
    lv_obj_set_style_border_opa(shackle, LV_OPA_COVER, 0);
    lv_obj_set_style_border_side(shackle, LV_BORDER_SIDE_TOP | LV_BORDER_SIDE_LEFT | LV_BORDER_SIDE_RIGHT, 0);
    lv_obj_set_style_radius(shackle, 7, 0);
    lv_obj_remove_flag(shackle, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *body = lv_obj_create(icon);
    lv_obj_remove_style_all(body);
    lv_obj_set_size(body, 22, 15);
    lv_obj_align(body, LV_ALIGN_BOTTOM_MID, 0, -3);
    lv_obj_set_style_bg_color(body, color, 0);
    lv_obj_set_style_bg_opa(body, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(body, 3, 0);
    lv_obj_remove_flag(body, LV_OBJ_FLAG_CLICKABLE);
    return icon;
}

/* 2026-10-23(사용자 지적 — "화면에 아무 반응이 없어서 몰랐네") — 몇 초 걸리는 꺼내기·재연결 동안 "진행 중" 팝업을 먼저 그려 둠.
 * 작업은 LVGL 태스크에서 동기로 돌아 그 사이엔 다시 그려지지 않으므로 lv_refr_now로 먼저 그림. 끝나면 지우고 결과 팝업 */
static lv_obj_t *show_busy_popup(const char *message)
{
    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_NOTICE, MODAL_KIND_NORMAL);
    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text(msg, message);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_refr_now(NULL);
    return box;
}

static void close_busy_popup(lv_obj_t *box)
{
    if (!box) return;
    lv_obj_delete(lv_obj_get_parent(box));   /* create_modal의 오버레이째 */
    resume_bg_timers();
}

static void cb_sd_eject_confirmed(void *ctx)
{
    (void)ctx;
    lv_obj_t *busy = show_busy_popup(ui_str(STR_MSG_SD_EJECTING));   /* 멈추기는 저장이 끝나길 기다림(LVGL 태스크) */
    esp_err_t e = sd_storage_eject();
    close_busy_popup(busy);
    sd_eject_icon_update();
    refresh_storage_status_label();
    show_alert_popup(ui_str(e == ESP_OK ? STR_MSG_SD_EJECT_DONE : STR_MSG_SD_EJECT_FAIL), e == ESP_OK ? MODAL_KIND_NORMAL : MODAL_KIND_WARNING);
}

static void cb_sd_eject_icon(lv_event_t *e)
{
    (void)e;
    if (!sd_storage_is_ejected()) {
        show_confirm_popup(ui_str(STR_MSG_SD_EJECT_CONFIRM), MODAL_KIND_NORMAL, cb_sd_eject_confirmed, NULL);
        return;
    }
    /* 멈춘 상태 — 다시 마운트(해결 팝업의 재마운트와 같은 검증) */
    lv_obj_t *busy = show_busy_popup(ui_str(STR_MSG_SD_REMOUNTING));
    esp_err_t err = sd_storage_reconnect();
    bool ok = (err == ESP_OK) && sd_verify_healthy();
    close_busy_popup(busy);
    if (ok) clear_sd_io_fail();
    sd_eject_icon_update();
    refresh_storage_status_label();
    show_alert_popup(ui_str(ok ? STR_MSG_SD_RECONNECT_OK : STR_MSG_SD_RECONNECT_FAIL), ok ? MODAL_KIND_NORMAL : MODAL_KIND_WARNING);
}

/* 2026-09-11(사용자 지적 — "리마운트, 포맷 실패시 팝업이 모두 다 닫히네, 직전으로
 * 돌아가야되는데") — 실패하면 해결(Resolve) 선택팝업을 안 닫고 그 위에 결과팝업만 띄워서,
 * 결과팝업을 확인하면 다시 해결 팝업(다른 조치를 또 고를 수 있음)으로 돌아가게 함. 성공했을
 * 때만 해결 팝업까지 같이 닫음(문제가 실제로 풀렸으니 더 고를 게 없음) */
/* 2026-10-22(사용자 지시 — "재마운트는 팝업에 미리 시간이 걸린다고 써주고, 입력할 수 있는 단추만 disable") — 재마운트·포맷은
 * LVGL 태스크에서 동기로 약 7초(10-22 실측: FAT 검사 6.5초). 그동안 해결 팝업의 단추(X 포함)를 막고, 막힌 모습을 먼저 그림 */
static void sd_resolve_set_busy(lv_obj_t *obj, bool busy)
{
    if (!obj) return;
    if (lv_obj_check_type(obj, &lv_button_class)) {
        if (busy) lv_obj_add_state(obj, LV_STATE_DISABLED);
        else lv_obj_remove_state(obj, LV_STATE_DISABLED);
    }
    uint32_t n = lv_obj_get_child_count(obj);
    for (uint32_t i = 0; i < n; i++) sd_resolve_set_busy(lv_obj_get_child(obj, i), busy);
}

static void cb_sd_reconnect_tap(lv_event_t *e)
{
    lv_obj_t *resolve_overlay = lv_obj_get_parent(lv_obj_get_parent(lv_obj_get_parent(lv_event_get_target(e))));
    sd_resolve_set_busy(resolve_overlay, true);
    lv_refr_now(NULL);   /* 막힌 단추를 먼저 그림 — 아래 동안은 화면이 다시 그려지지 않음 */
    esp_err_t err = sd_storage_reconnect();
    sd_resolve_set_busy(resolve_overlay, false);
    if (err == ESP_OK && sd_verify_healthy()) {
        clear_sd_io_fail();
        cb_modal_close(e);  /* 성공 — 해결 팝업도 같이 닫음 */
        show_alert_popup(ui_str(STR_MSG_SD_RECONNECT_OK), MODAL_KIND_NORMAL);
    } else {
        show_alert_popup(ui_str(STR_MSG_SD_RECONNECT_FAIL), MODAL_KIND_WARNING);  /* 실패 — 해결 팝업은 그대로 둠 */
    }
    refresh_storage_status_label();
}

/* ctx = 해결(Resolve) 팝업의 오버레이(cb_sd_format_tap이 확인팝업 열기 전에 미리 챙겨서
 * 넘김) — 성공했을 때만 이걸 직접 닫음. show_confirm_popup()이 내부적으로 s_last_modal을
 * 확인팝업 자신으로 덮어써버려서(그리고 Yes 누르면 그 확인팝업 자체도 먼저 닫혀버려서)
 * s_last_modal로는 더 이상 해결 팝업을 못 찾음 — 그래서 ctx로 직접 전달받음 */
static void cb_sd_format_confirmed(void *ctx)
{
    lv_obj_t *resolve_overlay = (lv_obj_t *)ctx;
    sd_resolve_set_busy(resolve_overlay, true);   /* 2026-10-22 — 위 sd_resolve_set_busy 주석 */
    lv_refr_now(NULL);
    esp_err_t err = sd_storage_format();
    sd_resolve_set_busy(resolve_overlay, false);
    if (err == ESP_OK && sd_verify_healthy()) {
        clear_sd_io_fail();
        clear_sd_vol_warns_if_dual();
        if (resolve_overlay) {
            lv_obj_delete(resolve_overlay);
            resume_bg_timers();
        }
        show_alert_popup(ui_str(STR_MSG_SD_FORMAT_OK), MODAL_KIND_NORMAL);
    } else {
        show_alert_popup(ui_str(STR_MSG_SD_FORMAT_FAIL), MODAL_KIND_WARNING);  /* 실패 — 해결 팝업은 그대로 둠 */
    }
    refresh_storage_status_label();
}

static void cb_sd_format_tap(lv_event_t *e)
{
    /* 해결(Resolve) 팝업은 안 닫고, 그 오버레이를 확인팝업 콜백에 넘겨서 성공 시에만
     * 닫게 함(위 주석 참고) — 되돌릴 수 없는 동작이라 확인팝업이 먼저 뜸 */
    lv_obj_t *btn = lv_event_get_target(e);
    lv_obj_t *resolve_overlay = lv_obj_get_parent(lv_obj_get_parent(lv_obj_get_parent(btn)));
    show_confirm_popup(ui_str(STR_MSG_SD_FORMAT_CONFIRM), MODAL_KIND_WARNING, cb_sd_format_confirmed, resolve_overlay);
}

/* 2026-09-11(재설계 — 사용자 지시: "단순 재시도만으론... 무한루프잖아", "Resolve 누르면
 * 포맷할지, 재마운트할지 묻는 팝업이 떠야지") — 에러목록 팝업(5008/5009 행)의 공용 "해결"
 * 버튼. 행위(포맷/재연결)가 있는 팝업이라 X로 닫힘(사용자 지시: "행위가 있는 팝업이니까"),
 * [[project_cntl_popup_close_vs_action_buttons]] */
static void cb_sd_resolve_tap(lv_event_t *e)
{
    cb_close_error_warn_popup(e);  /* 에러목록 팝업부터 닫고 선택팝업으로 교체 */

    pause_bg_timers();
    lv_obj_t *overlay = lv_obj_create(lv_screen_active());
    lv_obj_set_size(overlay, LV_PCT(100), LV_PCT(100));
    lv_obj_set_style_bg_color(overlay, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(overlay, 0, 0);
    lv_obj_set_style_radius(overlay, 0, 0);

    lv_obj_t *box = lv_obj_create(overlay);
    lv_obj_set_size(box, LV_PCT(80), LV_SIZE_CONTENT);
    lv_obj_center(box);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    s_last_modal = box;

    add_page_popup_header(box, ui_str(STR_TITLE_SD_RESOLVE), cb_modal_close, NULL);

    /* 2026-10-15(SD 개선 4단계) — 무엇을 하면 되는지 안내(전원을 끄지 말 것, 카드를 바꿔 끼우고 재마운트, 포맷은 마지막) */
    lv_obj_t *guide = lv_label_create(box);
    lv_obj_set_width(guide, LV_PCT(100));
    lv_label_set_long_mode(guide, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(guide, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text_fmt(guide, ui_str(STR_MSG_SD_RESOLVE_GUIDE), (unsigned)stats_store_get_unsynced());

    lv_obj_t *btn_row = lv_obj_create(box);
    lv_obj_set_size(btn_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(btn_row, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(btn_row, 0, 0);
    add_modal_button(btn_row, STR_BTN_SD_RECONNECT, cb_sd_reconnect_tap, NULL);
    add_modal_button(btn_row, STR_BTN_SD_FORMAT, cb_sd_format_tap, NULL);
}

/* 아래에서 씀 — 정의는 판넬 표시 코드 근처(display_photo 옆) */
static bool decode_jpeg_scaled(const uint8_t *jpeg_data, size_t jpeg_len,
                                uint16_t target_w, uint16_t target_h,
                                uint8_t *out_buf, size_t out_cap,
                                uint16_t *out_w, uint16_t *out_h, size_t *out_len);
static void fill_rgb565_dsc(lv_image_dsc_t *dsc, uint8_t *pixel_buf, uint16_t w, uint16_t h, size_t len);

/* ════════════════════════════════════════════════════════════
 * 장치 연결/설정 팝업 — 미연결(연결 허용 확인) / 연결됨(설정+연결해제)
 * ════════════════════════════════════════════════════════════ */
/* ════════════════════════════════════════════════════════════
 * 2026-10-28(사용자 설계 — 고정 자리, sensor_registry.h) — 대치 팝업. 새 보드의 센서가 자리를 못 정하면(자리가 1개인 종류인데
 * 그 자리의 기기가 연결돼 있음 / 자리가 여럿인 종류) 센서마다 하나씩 물음. 고른 것은 node_hub에 기억시키고 다시 연결 요청 —
 * 남은 질문이 있으면 다음 팝업. 예전(09-28)의 "상한 초과, 먼저 연결 해제하세요" 알림을 대신함
 * ════════════════════════════════════════════════════════════ */
static void stats_sensing_label(uint16_t sensing, uint8_t chan_type, uint8_t attr, char *out, size_t cap);
static uint8_t stats_sensing_attr(const sreg_sensing_t *g);

typedef struct {
    uint8_t          mac[6];
    sreg_decision_t  dec;
    sreg_plan_t      plan;
    sreg_plan_item_t item;     /* 지금 묻는 센서 */
    int              pick;     /* 고른 후보(연결된 기기 확인용) */
    char             text[256];
    char             cand_text[SREG_MAX_SLOTS][96];
} slot_question_t;
static slot_question_t *s_slotq = NULL;   /* PSRAM, 처음 쓸 때 */

/* 자리 이름: 캠은 "캠 N", 센서는 그래프·기록과 같은 센싱 이름 */
static void slot_label(uint16_t sensing, char *out, size_t cap)
{
    sreg_sensing_t g;
    if (!sreg_get_sensing(sensing, &g)) { snprintf(out, cap, "#%u", (unsigned)sensing); return; }
    if (g.what == SREG_WHAT_CAMERA) { snprintf(out, cap, ui_str(STR_CAM_SLOT_FMT), (unsigned)g.ordinal); return; }
    stats_sensing_label(g.id, g.what, stats_sensing_attr(&g), out, cap);
}

/* 보드 이름: 별명, 없으면 주소 끝 3바이트(기기 이름 "S023E04"의 뒤와 같음) */
static void board_label(const uint8_t mac[6], char *out, size_t cap)
{
    const char *a = device_config_get_alias_display(mac);
    if (a[0]) snprintf(out, cap, "%s", a);
    else snprintf(out, cap, "%02X%02X%02X", mac[3], mac[4], mac[5]);
}

/* 후보 한 줄: "자리 (보드) - 연결됨" — 2026-11-14 가운뎃점(U+00B7)은 Montserrat에 없어서 깨짐.
 * 배지보드(unit)는 "보드 - 연결됨"(위치 = 보드) */
static void slot_cand_text(const sreg_cand_t *c, bool unit, char *out, size_t cap)
{
    char sl[40], bl[40];
    if (unit) {
        board_label(c->board, bl, sizeof(bl));
        snprintf(out, cap, "%s - %s", bl, ui_str(c->live ? STR_SLOT_LIVE : STR_SLOT_NOT_LIVE));
        return;
    }
    slot_label(c->sensing, sl, sizeof(sl));
    if (c->sensor) board_label(c->board, bl, sizeof(bl));
    else bl[0] = '\0';
    snprintf(out, cap, "%s%s%s%s - %s", sl, bl[0] ? " (" : "", bl, bl[0] ? ")" : "",
             ui_str(c->live ? STR_SLOT_LIVE : STR_SLOT_NOT_LIVE));
}

static void show_slot_question_popup(void);

/* 고른 것을 기억하고 다시 연결 요청 — 다 정해지면 연결이 진행되고, 남은 질문이 있으면 다음 팝업 */
static void slot_choose(uint16_t target)
{
    sreg_decision_t *d = &s_slotq->dec;
    int k = 0;
    while (k < d->n && d->c[k].port != s_slotq->item.port) k++;
    if (k == d->n) {
        if (d->n >= ESP_NOW_MAX_SENSORS) return;
        d->n++;
    }
    d->c[k].port = s_slotq->item.port;
    d->c[k].target = target;
    /* 2026-11-14 — 배지보드는 보드 단위: 보드의 모든 포트에 같은 선택 */
    for (int i = 0; s_slotq->item.unit && i < s_slotq->plan.n; i++) {
        uint8_t port = s_slotq->plan.it[i].port;
        int j = 0;
        while (j < d->n && d->c[j].port != port) j++;
        if (j == d->n) {
            if (d->n >= ESP_NOW_MAX_SENSORS) break;
            d->n++;
        }
        d->c[j].port = port;
        d->c[j].target = target;
    }
    node_hub_set_slot_decision(s_slotq->mac, d);
    if (node_hub_request_pair(s_slotq->mac) != NODE_GATE_OK) show_slot_question_popup();
}

/* 연결된 기존 기기를 끊고 그 자리를 대치(확인 뒤) */
static void slot_replace_live_yes(void *ctx)
{
    (void)ctx;
    const sreg_cand_t *c = &s_slotq->item.cand[s_slotq->pick];
    node_hub_unpair(c->board);
    slot_choose(c->sensor);
}

static void cb_slot_pick(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    cb_modal_close(e);
    if (i < 0) { slot_choose(0); return; }   /* 신규 */
    s_slotq->pick = i;
    const sreg_cand_t *c = &s_slotq->item.cand[i];
    if (!c->live) { slot_choose(c->sensor); return; }
    snprintf(s_slotq->text, sizeof(s_slotq->text), ui_str(STR_MSG_SLOT_REPLACE_LIVE_FMT), s_slotq->cand_text[i]);
    show_confirm_popup(s_slotq->text, MODAL_KIND_WARNING, slot_replace_live_yes, NULL);
}

/* 모달 버튼(글을 직접 받음 — 후보 이름) */
static lv_obj_t *add_modal_text_button(lv_obj_t *parent, const char *text, lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    lv_obj_set_user_data(btn, (void *)cb);   /* 웹 합성용(add_modal_button과 같음) */
    lv_obj_set_width(btn, LV_PCT(100));
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_center(lbl);
    return btn;
}

static void show_slot_question_popup(void)
{
    if (!s_slotq) return;
    node_hub_slot_gate(s_slotq->mac, &s_slotq->plan);
    const sreg_plan_item_t *it = NULL;
    for (int i = 0; i < s_slotq->plan.n && !it; i++) {
        uint8_t st = s_slotq->plan.it[i].state;
        if (st == SREG_ITEM_ASK || st == SREG_ITEM_BLOCKED) it = &s_slotq->plan.it[i];
    }
    if (!it) return;
    s_slotq->item = *it;
    it = &s_slotq->item;
    char newname[40];
    board_label(s_slotq->mac, newname, sizeof(newname));
    for (int i = 0; i < it->ncand; i++) slot_cand_text(&it->cand[i], it->unit, s_slotq->cand_text[i], sizeof(s_slotq->cand_text[i]));

    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_SLOT, MODAL_KIND_NORMAL);
    lv_obj_t *msg = lv_label_create(box);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    if (it->state == SREG_ITEM_BLOCKED) {
        /* 자리가 1개인 종류 — 연결된 기존 기기를 끊고 대치할지 */
        int c = 0;
        if (it->unit) c = it->loc >= 0 ? it->loc : 0;   /* 배지보드 — 고른 위치 */
        else while (c < it->ncand && it->cand[c].sensor != it->target) c++;
        if (c >= it->ncand) c = 0;
        s_slotq->pick = c;
        snprintf(s_slotq->text, sizeof(s_slotq->text), ui_str(STR_MSG_SLOT_REPLACE_FMT), newname,
                 it->ncand ? s_slotq->cand_text[c] : "?");
        lv_label_set_text(msg, s_slotq->text);
        s_confirm_state.fn = slot_replace_live_yes;
        s_confirm_state.ctx = NULL;
        lv_obj_t *btn_row = create_modal_btn_row(box);
        add_modal_button(btn_row, STR_BTN_CANCEL, cb_modal_close, NULL);
        add_modal_button(btn_row, STR_BTN_REPLACE, cb_confirm_yes_trampoline, &s_confirm_state);
        return;
    }
    /* 자리가 여럿인 종류 — 대치할 자리를 고르거나 신규 */
    /* 2026-11-14 — 신규로 붙일 수 없으면 "신규" 안내도 버튼도 없음 */
    ui_str_id_t ask_id = it->unit ? (it->can_new ? STR_MSG_UNIT_ASK_FMT : STR_MSG_UNIT_ASK_ONLY_FMT)
                                  : (it->can_new ? STR_MSG_SLOT_ASK_FMT : STR_MSG_SLOT_ASK_ONLY_FMT);
    snprintf(s_slotq->text, sizeof(s_slotq->text), ui_str(ask_id), newname);
    lv_label_set_text(msg, s_slotq->text);
    lv_obj_t *col = lv_obj_create(box);
    lv_obj_set_size(col, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(col, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(col, 0, 0);
    lv_obj_set_style_pad_all(col, 0, 0);
    lv_obj_set_style_pad_row(col, 6, 0);
    for (int i = 0; i < it->ncand; i++) {
        if (!it->cand[i].sensor) continue;   /* 센서 없는 옛 자리는 고를 수 없음(자리 목록에서 지움) */
        add_modal_text_button(col, s_slotq->cand_text[i], cb_slot_pick, (void *)(intptr_t)i);
    }
    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_modal_close, NULL);
    if (it->can_new) add_modal_button(btn_row, STR_BTN_NEW, cb_slot_pick, (void *)(intptr_t)-1);
}

static void start_slot_question(const uint8_t mac[6])
{
    if (!s_slotq) s_slotq = heap_caps_calloc(1, sizeof(*s_slotq), MALLOC_CAP_SPIRAM);
    if (!s_slotq) return;
    if (memcmp(s_slotq->mac, mac, 6) != 0) memset(&s_slotq->dec, 0, sizeof(s_slotq->dec));   /* 다른 기기면 새로 */
    memcpy(s_slotq->mac, mac, 6);
    show_slot_question_popup();
}

/* 처음 보는 센스는 센서 목록을 PAIR_ACK에서야 알아서, 거절이 recv 태스크에서 늦게 옴 — LVGL 태스크로 넘겨 팝업 */
static uint8_t s_rejected_mac[6];
static void cb_async_slot_question(void *user_data)
{
    (void)user_data;
    start_slot_question(s_rejected_mac);
}

static void on_pair_rejected_event(const uint8_t mac[6], node_slot_gate_t gate)
{
    (void)gate;
    memcpy(s_rejected_mac, mac, 6);
    ui_post(cb_async_slot_question, NULL);
}

static void cb_pair_confirm(lv_event_t *e)
{
    node_hub_node_t *node = (node_hub_node_t *)lv_event_get_user_data(e);
    node_slot_gate_t gate = node_hub_request_pair(node->mac);
    cb_modal_close(e);
    if (gate != NODE_GATE_OK) start_slot_question(node->mac);
}

static void cb_unpair_confirm(void *ctx)
{
    node_hub_node_t *node = (node_hub_node_t *)ctx;
    node_hub_unpair(node->mac);
}

static void show_pair_confirm_popup(node_hub_node_t *node)
{
    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_CONFIRM, MODAL_KIND_NORMAL);

    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text_fmt(msg, "%s\n%s", node->name, ui_str(STR_MSG_PAIR_CONFIRM));
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_modal_close, NULL);
    add_modal_button(btn_row, STR_BTN_CONFIRM, cb_pair_confirm, node);
}

/* 연결된 장치를 탭했을 때 — 지금은 장치별 설정 항목이 없어서 연결 해제 확인만 함
 * (설정 항목 생기면 여기 확장 예정, 예: CAM 화이트밸런스/촬영주기) */
static void show_unpair_confirm_popup(node_hub_node_t *node)
{
    char msg[64];
    snprintf(msg, sizeof(msg), "%s\n%s", node->name, ui_str(STR_MSG_UNPAIR_CONFIRM));
    show_confirm_popup(msg, MODAL_KIND_NORMAL, cb_unpair_confirm, node);
}

/* ════════════════════════════════════════════════════════════
 * 영상(Camera) 그룹박스 — 발견된 CAM 리스트(연결중/연결됨), 탭하면 위 팝업
 * ════════════════════════════════════════════════════════════ */
static lv_obj_t          *s_camera_list = NULL;
/* 2026-08-21 — 내부(비-PSRAM) DRAM이 httpd_start 실패(5005)를 겪을 만큼 빠듯했던 걸 실기로
 * 확인 — PSRAM으로 옮김(ui_init()에서 할당) */
static node_hub_node_t *s_camera_nodes = NULL;
static node_hub_node_t *s_camera_nodes_prev = NULL;
static int                s_camera_count_prev = -1;  /* -1: 아직 비교 대상 없음(첫 실행은 항상 그림) */

/* 요약판넬(s_summary_row_objs)과 동일한 이유(2026-08-10) — 행 구조 자체는 ever_paired
 * 기준으로만 다시 그려지므로, 라디오 레벨 paired 토글(페어됨<->통신 중)만으로는 재생성이
 * 안 트리거됨 — 이 배열로 행 텍스트만 매 틱 따로 갱신 */
static lv_obj_t *s_camera_row_objs[NODE_HUB_MAX_NODES];
static uint8_t   s_camera_row_macs[NODE_HUB_MAX_NODES][6];
static char      s_camera_row_names[NODE_HUB_MAX_NODES][ESP_NOW_LINK_NAME_LEN];
static int       s_camera_row_count = 0;

static void force_camera_list_redraw(void)
{
    s_camera_count_prev = -1;
}

/* 화면에 실제로 보이는 정보만 비교(last_seen_ms는 keepalive마다 바뀌지만 화면엔 안 나오므로
 * 제외) — 매초 리스트를 통째로 지우고 다시 그리던 게 터치 처리와 간섭해서 반응이 느려지거나
 * 안 먹는 문제(연결해제 팝업, 언어 라디오 버튼 모두)의 원인이었음, 바뀐 게 없으면 건너뜀 */
/* 2026-08-10 connectionless 모델 정정(사용자 지적) — 화면에 보이는 "바뀜" 여부는
 * ever_paired(세션 내 한 번이라도 페어링됨, sticky) 기준이어야 함. 라디오 레벨 paired는
 * CAM 딥슬립 사이클마다 정상적으로 순간 false를 스치므로, 이 필드로 비교하면 매 사이클
 * 리스트가 깜빡이며 다시 그려짐(사용자 지적 — 목록/판넬이 끊김처럼 보이는 원인) */
static bool node_display_equal(const node_hub_node_t *a, const node_hub_node_t *b)
{
    return memcmp(a->mac, b->mac, sizeof(a->mac)) == 0 &&
           a->kind == b->kind && a->ever_paired == b->ever_paired &&
           strcmp(a->name, b->name) == 0;
}

/* 2026-09-08(연결 기능 주화면 이관) — 이 목록은 이제 "대기중"(WAITING) 전용이라(연결된
 * 장치는 s_camera_dash_list로 이관, 탭하면 개별설정 팝업) 항상 페어링 확인만 뜸 */
static void cb_camera_item_clicked(lv_event_t *e)
{
    lv_obj_t *btn = lv_event_get_target(e);
    node_hub_node_t *node = (node_hub_node_t *)lv_obj_get_user_data(btn);
    if (!node) return;
    show_pair_confirm_popup(node);
}

/* 행 텍스트만(WAITING/PAIRED/ACTIVE 상태문구) 매 틱 갱신 — 구조(행 개수/순서)는 안 건드림,
 * refresh_camera_list()가 실제로 다시 그렸을 때만 s_camera_row_count가 갱신되므로 그 전까진
 * 이전 행 목록을 그대로 갱신함(요약판넬과 동일 패턴, 2026-08-10) */
/* 2026-10-27(사용자 요청) — 대기 목록 행: 접속한 적 있는 기기는 "이전: 별명"(별명이 없으면 이름), 처음 보는 기기는 "새 장치".
 * 글이 길어져 정적 버퍼(스택에 안 둠 — LVGL 태스크에서만 부름) */
static char s_pending_row_text[160];
static const char *pending_row_text(const uint8_t *mac, const char *name, ui_str_id_t status_id)
{
    if (device_config_is_known_device(mac)) {
        const char *alias = device_config_get_alias_display(mac);
        snprintf(s_pending_row_text, sizeof(s_pending_row_text), "%s (%s) %s %s", name, ui_str(status_id),
                 ui_str(STR_PENDING_AS_WAS), alias[0] ? alias : name);
    } else {
        snprintf(s_pending_row_text, sizeof(s_pending_row_text), "%s (%s) %s", name, ui_str(status_id), ui_str(STR_PENDING_NEW));
    }
    return s_pending_row_text;
}

static uint32_t text_hash(const char *s)
{
    uint32_t h = 2166136261u;   /* FNV-1a */
    while (*s) { h ^= (uint8_t)*s++; h *= 16777619u; }
    return h;
}

static void refresh_camera_row_status_text(void)
{
    for (int i = 0; i < s_camera_row_count; i++) {
        hub_conn_state_t st = node_hub_get_conn_state(s_camera_row_macs[i]);
        ui_str_id_t status_id = (st == HUB_CONN_STATE_WAITING) ? STR_STATUS_CONNECTING
                               : (st == HUB_CONN_STATE_ACTIVE) ? STR_STATUS_ACTIVE
                               : STR_STATUS_PAIRED;
        /* 2026-09-28(페어링 구성 강제) → 2026-10-28(고정 자리) — 자리가 정해지지 않아 자동 연결이 안 되는 기기 */
        if (st == HUB_CONN_STATE_WAITING) {
            node_slot_gate_t g = node_hub_slot_gate(s_camera_row_macs[i], NULL);
            if (g != NODE_GATE_OK) status_id = (g == NODE_GATE_ASK) ? STR_STATUS_CHOOSE : STR_STATUS_QUOTA_FULL;
        }
        const char *txt = pending_row_text(s_camera_row_macs[i], s_camera_row_names[i], status_id);
        lv_obj_t *lbl = lv_obj_get_child(s_camera_row_objs[i], 0);
        if (lbl) lv_label_set_text(lbl, txt);
    }
}

static void refresh_camera_list(lv_timer_t *t)
{
    (void)t;
    if (!s_camera_nodes || !s_camera_nodes_prev) return;  /* PSRAM 할당 실패 시(극히 드묾) */
    int total = node_hub_get_nodes(HUB_NODE_KIND_CAM, s_camera_nodes, NODE_HUB_MAX_NODES);

    /* 2026-09-08(연결 기능 주화면 이관) — 이 목록은 이제 "대기중"만 보여줌(연결된 장치는
     * s_camera_dash_list로 이관). node_display_equal은 conn_state를 안 보므로(mac/kind/
     * ever_paired/name만 비교) 대기중<->연결 전이만으로는 원본 노드 비교로 재생성이 안
     * 트리거됨 — WAITING만 걸러낸 별도 스냅샷을 만들어 그걸로 비교해야 전이 시 행이
     * 실제로 나타나거나 사라짐 */
    node_hub_node_t waiting[NODE_HUB_MAX_NODES];
    int count = 0;
    for (int i = 0; i < total; i++) {
        if (node_hub_get_conn_state(s_camera_nodes[i].mac) != HUB_CONN_STATE_WAITING) continue;
        if (count < NODE_HUB_MAX_NODES) waiting[count++] = s_camera_nodes[i];
    }

    bool changed = (count != s_camera_count_prev);
    for (int i = 0; !changed && i < count; i++) {
        if (!node_display_equal(&waiting[i], &s_camera_nodes_prev[i])) changed = true;
    }
    if (changed) {
        memcpy(s_camera_nodes_prev, waiting, sizeof(node_hub_node_t) * count);
        s_camera_count_prev = count;

        /* 그 순간 사용자가 행을 누르고 있는 중이면 LVGL 입력장치가 방금 지워진 객체를 계속
         * 참조하게 돼서 이후 터치가 깨짐 — clean 직전에 이 리스트(자식 포함) 관련 입력장치
         * 상태를 먼저 리셋 */
        lv_indev_reset(NULL, s_camera_list);
        lv_obj_clean(s_camera_list);
        s_camera_row_count = 0;

        /* 대기중/연결된 장치가 하나도 없으면 "없음" 문구 대신 리스트 자체를 숨김 —
         * 측정기/카메라 상황판 판넬과 다르게, 이 리스트는 원래 대기중인 게 있을 때만
         * 보이는 컨트롤이라 "없음" 메시지 자체가 나올 상황이 아님(사용자 확인) */
        if (count == 0) {
            lv_obj_add_flag(s_camera_list, LV_OBJ_FLAG_HIDDEN);
            /* 2026-09-09(사용자 지시 — "Pending 보여줄 필요 없어" [비어있을 때]) */
            lv_obj_add_flag(s_camera_pending_lbl, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_remove_flag(s_camera_list, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_camera_pending_lbl, LV_OBJ_FLAG_HIDDEN);
            for (int i = 0; i < count; i++) {
                lv_obj_t *row = lv_list_add_button(s_camera_list, NULL, "");
                lv_obj_set_style_text_font(row, ui_font_get(UI_FONT_SIZE_18), 0);
                /* s_camera_nodes_prev는 위에서 이미 waiting[]을 memcpy해뒀으므로(영구 PSRAM
                 * 버퍼) 그 요소를 가리킴 — waiting[]은 이 함수 지역 스택 배열이라 함수
                 * 리턴 후 가리키면 안 됨(2026-09-08, 이관 중 바로잡음) */
                lv_obj_set_user_data(row, &s_camera_nodes_prev[i]);
                lv_obj_add_event_cb(row, cb_camera_item_clicked, LV_EVENT_CLICKED, NULL);
                if (i < NODE_HUB_MAX_NODES) {
                    s_camera_row_objs[i] = row;
                    memcpy(s_camera_row_macs[i], s_camera_nodes_prev[i].mac, 6);
                    strncpy(s_camera_row_names[i], s_camera_nodes_prev[i].name, ESP_NOW_LINK_NAME_LEN - 1);
                    s_camera_row_names[i][ESP_NOW_LINK_NAME_LEN - 1] = '\0';
                }
            }
            s_camera_row_count = (count < NODE_HUB_MAX_NODES) ? count : NODE_HUB_MAX_NODES;
        }
    }
    refresh_camera_row_status_text();  /* 2026-08-10 — 구조 변경 여부와 무관하게 매 틱 갱신 */
}

/* ════════════════════════════════════════════════════════════
 * 측정기(Sensor) 그룹박스 — 발견된 SENS 리스트(대기중/연결됨), 탭하면 위 팝업.
 * 2026-09-05(사용자 지시: "여기에 캠처럼... 같은 콘트롤을 써서 표시되야해") — 카메라
 * 그룹박스(refresh_camera_list 등)와 완전히 같은 패턴, HUB_NODE_KIND_SENS만 필터링.
 * 페어링/해제 팝업(show_pair_confirm_popup/show_unpair_confirm_popup)과 클릭 핸들러가
 * node->mac 기준으로만 동작하는 범용 코드라 그대로 재사용 — 새로 만들 필요 없음.
 * ════════════════════════════════════════════════════════════ */
static lv_obj_t          *s_sensor_list = NULL;
static node_hub_node_t *s_sensor_nodes = NULL;
static node_hub_node_t *s_sensor_nodes_prev = NULL;
static int                s_sensor_count_prev = -1;

static lv_obj_t *s_sensor_row_objs[NODE_HUB_MAX_NODES];
static uint8_t   s_sensor_row_macs[NODE_HUB_MAX_NODES][6];
static char      s_sensor_row_names[NODE_HUB_MAX_NODES][ESP_NOW_LINK_NAME_LEN];
static int       s_sensor_row_count = 0;

static void force_sensor_list_redraw(void)
{
    s_sensor_count_prev = -1;
}

/* 측정 주기 Apply 대상 선택(2026-09-05) — 카메라의 select_camera()와 동일 원칙(mac이 지금
 * 선택과 같으면 아무것도 안 함), 다만 여기선 목록 갱신을 새로 트리거하지 않음(측정기 목록은
 * 페어링 상태만 보여줄 뿐 이 선택과 무관). 선택이 바뀔 때마다 그 센서의 저장된 주기값으로
 * 드롭다운/Apply 버튼을 다시 맞춤 — 카메라는 대상이 하나뿐이라 이 재조정 자체가 없었음 */
static void select_sensor(const uint8_t *mac)
{
    if (s_has_selected_sensor && memcmp(s_selected_sensor_mac, mac, 6) == 0) return;
    memcpy(s_selected_sensor_mac, mac, 6);
    s_has_selected_sensor = true;

    if (s_sens_measure_dd) {
        /* 2026-09-18(모델 라이프사이클 원칙 리팩토링) — getter가 이제 미설정이어도 항상
         * 유효한 값(프리셋 목록에 실재하는 디폴트)을 반환하므로, 여기서 0-체크/별도 폴백
         * 없이 그대로 신뢰. find_value_index가 -1을 반환할 일이 구조적으로 없어짐 */
        int idx = find_value_index(s_sens_measure_interval_values,
            sizeof(s_sens_measure_interval_values) / sizeof(s_sens_measure_interval_values[0]),
            device_config_get_sens_sample_interval_sec(mac));
        lv_dropdown_set_selected(s_sens_measure_dd, (uint16_t)(idx >= 0 ? idx : 0));
    }
}

/* 2026-09-08(연결 기능 주화면 이관) — 이 목록은 이제 "대기중"(WAITING) 전용이라(연결된
 * 장치는 s_sensor_dash_list로 이관, 탭하면 개별설정 팝업이 select_sensor()도 그때 대신
 * 불러줌) 항상 페어링 확인만 뜸 — 예전의 "탭하면 조용히 측정주기 대상도 선택" 버그(사용자
 * 지적: "지금도 안되잖아" — 탭할 때마다 연결해제 팝업까지 같이 떠서 대상만 조용히 바꾸는 게
 * 사실상 불가능했음)는 개별설정 팝업으로 대체되며 자연히 해소됨 */
static void cb_sensor_item_clicked(lv_event_t *e)
{
    lv_obj_t *btn = lv_event_get_target(e);
    node_hub_node_t *node = (node_hub_node_t *)lv_obj_get_user_data(btn);
    if (!node) return;
    show_pair_confirm_popup(node);
}

static uint32_t s_sensor_row_last_hash[NODE_HUB_MAX_NODES];   /* 2026-10-27 — 글 대신 해시(글이 길어짐) */

static void refresh_sensor_row_status_text(void)
{
    for (int i = 0; i < s_sensor_row_count; i++) {
        hub_conn_state_t st = node_hub_get_conn_state(s_sensor_row_macs[i]);
        ui_str_id_t status_id = (st == HUB_CONN_STATE_WAITING) ? STR_STATUS_CONNECTING
                               : (st == HUB_CONN_STATE_ACTIVE) ? STR_STATUS_ACTIVE
                               : STR_STATUS_PAIRED;
        /* 2026-09-28(페어링 구성 강제) → 2026-10-28(고정 자리) — 자리가 정해지지 않아 자동 연결이 안 되는 기기 */
        if (st == HUB_CONN_STATE_WAITING) {
            node_slot_gate_t g = node_hub_slot_gate(s_sensor_row_macs[i], NULL);
            if (g != NODE_GATE_OK) status_id = (g == NODE_GATE_ASK) ? STR_STATUS_CHOOSE : STR_STATUS_QUOTA_FULL;
        }
        const char *txt = pending_row_text(s_sensor_row_macs[i], s_sensor_row_names[i], status_id);
        /* 2026-09-06(실기 발견 — s_summary_row_last_text 선언부 설명 참고) */
        uint32_t hsh = text_hash(txt);
        if (s_sensor_row_last_hash[i] == hsh) continue;
        lv_obj_t *lbl = lv_obj_get_child(s_sensor_row_objs[i], 0);
        if (lbl) {
            lv_label_set_text(lbl, txt);
            s_sensor_row_last_hash[i] = hsh;
        }
    }
}

static void refresh_sensor_list(lv_timer_t *t)
{
    (void)t;
    if (!s_sensor_nodes || !s_sensor_nodes_prev) return;  /* PSRAM 할당 실패 시(극히 드묾) */
    int total = node_hub_get_nodes(HUB_NODE_KIND_SENS, s_sensor_nodes, NODE_HUB_MAX_NODES);

    /* 2026-09-08(연결 기능 주화면 이관) — refresh_camera_list와 동일 이유로 WAITING만 걸러낸
     * 별도 스냅샷 사용(node_display_equal은 conn_state를 안 봄) */
    node_hub_node_t waiting[NODE_HUB_MAX_NODES];
    int count = 0;
    for (int i = 0; i < total; i++) {
        if (node_hub_get_conn_state(s_sensor_nodes[i].mac) != HUB_CONN_STATE_WAITING) continue;
        if (count < NODE_HUB_MAX_NODES) waiting[count++] = s_sensor_nodes[i];
    }

    bool changed = (count != s_sensor_count_prev);
    for (int i = 0; !changed && i < count; i++) {
        if (!node_display_equal(&waiting[i], &s_sensor_nodes_prev[i])) changed = true;
    }
    if (changed) {
        memcpy(s_sensor_nodes_prev, waiting, sizeof(node_hub_node_t) * count);
        s_sensor_count_prev = count;

        lv_indev_reset(NULL, s_sensor_list);
        lv_obj_clean(s_sensor_list);
        s_sensor_row_count = 0;

        if (count == 0) {
            lv_obj_add_flag(s_sensor_list, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_sensor_pending_lbl, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_remove_flag(s_sensor_list, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(s_sensor_pending_lbl, LV_OBJ_FLAG_HIDDEN);
            for (int i = 0; i < count; i++) {
                lv_obj_t *row = lv_list_add_button(s_sensor_list, NULL, "");
                lv_obj_set_style_text_font(row, ui_font_get(UI_FONT_SIZE_18), 0);
                /* s_sensor_nodes_prev(영구 PSRAM 버퍼)를 가리킴 — waiting[]은 지역 스택
                 * 배열이라 함수 리턴 후 가리키면 안 됨(refresh_camera_list와 동일 수정) */
                lv_obj_set_user_data(row, &s_sensor_nodes_prev[i]);
                lv_obj_add_event_cb(row, cb_sensor_item_clicked, LV_EVENT_CLICKED, NULL);
                if (i < NODE_HUB_MAX_NODES) {
                    s_sensor_row_objs[i] = row;
                    memcpy(s_sensor_row_macs[i], s_sensor_nodes_prev[i].mac, 6);
                    strncpy(s_sensor_row_names[i], s_sensor_nodes_prev[i].name, ESP_NOW_LINK_NAME_LEN - 1);
                    s_sensor_row_names[i][ESP_NOW_LINK_NAME_LEN - 1] = '\0';
                    s_sensor_row_last_hash[i] = 0;  /* 새로 만든 라벨 — 다음 틱에 무조건 한 번은 채워지도록 */
                }
            }
            s_sensor_row_count = (count < NODE_HUB_MAX_NODES) ? count : NODE_HUB_MAX_NODES;
        }
    }
    refresh_sensor_row_status_text();
}

/* ════════════════════════════════════════════════════════════
 * 상황판 — 판넬 3개: 요약 / 측정기 / 카메라
 * ════════════════════════════════════════════════════════════ */

/* 판넬 하나 생성 — 제목 라벨을 넣고 box 자체를 반환(내용물은 호출부가 box의 직접 자식으로
 * 채움 — 예전엔 여기서 빈 content 래퍼를 하나 더 만들어서 반환했는데, 자식이 하나뿐이거나
 * box와 같은 방향(COLUMN)인 경우엔 그 래퍼가 아무 역할도 안 해서 제거함). idx는
 * s_dash_title[] 저장 위치(언어 전환 갱신용) — 0=요약,1=측정기,2=카메라 */

static lv_obj_t *create_dashboard_panel(lv_obj_t *parent, ui_str_id_t title_id, int idx)
{
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_set_size(box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    /* inner padding(판넬 테두리↔제목/내용)은 기본테마 값(pad_all=20px) 유지가 원칙이지만,
     * 위쪽만 2px 살짝 줄임(2026-08-09, 사용자 지시 — 탭바↔판넬 간격 조정 이어서). 판넬 안
     * 항목 간 간격(row-to-row gap)은 기본값(11px)에서 10px로 명시 지정 */
    lv_obj_set_style_pad_top(box, 18, 0);
    lv_obj_set_style_pad_row(box, 10, 0);

    lv_obj_t *title = lv_label_create(box);
    lv_label_set_text(title, ui_str(title_id));
    lv_obj_set_style_text_font(title, ui_font_get(UI_FONT_SIZE_18), 0);
    s_dash_title[idx] = title;

    return box;
}

/* ════════════════════════════════════════════════════════════
 * 목록(CAM SD카드 사진 목록) — 번호/촬영시간/크기 + 삭제버튼, 탭하면 그 사진을 요청해서
 * 플레이스홀더에 표시
 * ════════════════════════════════════════════════════════════ */
static void refresh_photo_list_ui(int select_index);  /* capture 팝업이 완료 시점에 씀 */
static void display_photo(uint8_t kind, uint32_t seq);  /* 아래 정의 — 탭 시 로컬 SD에서 바로 읽어 씀 */
static bool capture_popup_is_active(void);  /* 아래 정의(capture_popup_tick_fn 뒤) —
                                                cb_async_photo_result()가 지금촬영 진행팝업 자신의
                                                tick과 상태 소비를 두고 경쟁하지 않으려고 씀 */

/* Model: 선택 상태 그 자체(s_selected_kind/s_selected_seq) 하나만 바꿈 — View/Action은 절대
 * 안 건드림. OnTap(cb_photo_row_select)/목록 재구성(refresh_photo_list_ui) 전부 "선택이
 * 바뀌었다"는 사실만 여기로 알림. 웹도 이 함수를 직접 안 부르고 cb_photo_row_select 자체를
 * 탭 합성으로 거쳐 감(ui_main_inject_photo_select, "PC 원격제어처럼" 설계).
 * 2026-08-30 버그수정 — node_hub_note_user_action()이 예전엔 start_single_receive()
 * 안에서만(=실제 요청이 lv_async_call을 거쳐 시작될 때) 불려서, 탭/선택 시점과 그 사이에
 * 간극이 있었음. 이 간극에 WAKE_HELLO가 걸리면 적응형 판단(send_cask_sleep_now)이 아직
 * "방금 조작 있었음"을 못 보고 진짜 sleep_sec을 내보내는 레이스가 있었음(사용자 실기 확인:
 * 사진 전송 중에도 캠이 잠듦). 모델이 바뀌는 이 지점에서 바로(동기) 기록해서 간극을 없앰.
 * 2026-09-19 — file_id 대신 (kind,seq)로 재설계, 선택 즉시 display_photo()도 여기서 동기로
 * 호출(로컬 SD 읽기라 더 이상 "선택"과 "가져오기"를 별도 단계로 나눌 이유가 없음 — 예전엔
 * ESP-NOW 왕복이라 reconcile_selection/sync_selected_photo_if_needed로 분리해야 했었음) */
static void set_selected_photo(uint8_t kind, uint32_t seq)
{
    s_selected_kind = kind;
    s_selected_seq = seq;
    s_has_selected_photo = true;
    node_hub_note_user_action();
    display_photo(kind, seq);
}

/* 2026-08-10 — 사진가져오기/목록갱신/지금촬영/전체삭제 4곳이 전부 같은 문제를 겪고 있었음:
 * WAITING(진짜 연결 안 됨)일 때 그냥 요청+진행팝업을 띄우면, photo_rx.c 내부의
 * require_paired()가 요청 자체를 조용히 안 보내는데 팝업은 그걸 몰라서 cam_response_timeout_ms()
 * 예산을 다 채운 뒤에야 "무응답"으로 오인 표시함(3006/3007/4004 등, 원인이 다 같음). 액션마다
 * 반복 작성하지 않고 여기 한 곳으로 모음 — 나중에 SENS를 붙일 때도(같은 connectionless
 * WAITING/PAIRED/ACTIVE 모델이므로) mac만 바꿔 그대로 재사용 가능. what은 로그/토스트에 쓸
 * 짧은 동작 이름("사진 가져오기" 등, node_request_enqueue의 what과 같은 관례) */
static bool require_active_or_report(const uint8_t *mac, const char *what)
{
    if (node_hub_get_conn_state(mac) == HUB_CONN_STATE_WAITING) {
        ui_log_add_err(UI_ERR_NOT_PAIRED, "%s unavailable - waiting for CAM connection", what);
        return false;
    }
    return true;
}

/* 2026-09-19(SD 제거 재설계 — 사진목록 UI 로컬화) — 사진 수신 완료(성공/실패) 이벤트의 앱 쪽
 * 반응. 이제 photo_rx 상태 READY는 오직 "CAM이 방금 찍은 사진을 콘에 푸시해왔다"는
 * 뜻만 남음(지금촬영/주기촬영 둘 다 이 경로 하나로 도착 — CNTL이 먼저 요청해서 받아오는
 * photo_rx_fetch_by_id()는 더 이상 안 씀, CAM에 SD가 없어져 애초에 응답할 수도 없음).
 * SD 저장은 photo_rx.c의 handle_done()이 이미 동기로 끝내놓은 뒤에 이 이벤트가 옴 —
 * 여기선 상태만 소비(ack)하고, 지금 카메라 판넬이 열려있으면 로컬 목록도 최신화 */
static void cb_async_photo_result(void *user_data)
{
    (void)user_data;
    /* 지금촬영 진행팝업이 떠 있으면 그 팝업 자신의 tick(capture_popup_tick_fn)이 이 상태를
     * 직접 소비하고 목록도 자기 단계에서 새로고침함 — 여기서 먼저 소비해버리면 팝업이
     * 다음 틱에 상태를 놓쳐 정체 타임아웃으로 오판한다(2026-09-04 fetch_popup 시절과 동일
     * 이유) */
    if (capture_popup_is_active()) return;
    photo_rx_state_t st = photo_rx_get_state();
    if (st == PHOTO_RX_STATE_READY) {
        photo_rx_ready_ack();
        if (s_has_selected_cam) refresh_photo_list_ui(-1);  /* 주기촬영 등 배경 도착 — 선택은
                                                                 안 건드리고 목록만 최신화 */
    } else if (st == PHOTO_RX_STATE_ERROR) {
        photo_rx_clear();
    }
}

static void on_photo_result_event(void)
{
    ui_post(cb_async_photo_result, NULL);
}

/* 연결/끊기판 — 카메라 판넬이 다음 1초 대시보드 틱까지 안 기다리고 즉시 갱신되게(사용자
 * 설계: "앱도... 이 이벤트에서 다음 절차를 수행"). 실제 목록 재구성은 refresh_camera_list()
 * 자신의 스냅샷 비교가 담당 — 여기선 그걸 "지금 당장 다시 비교해" 하고 트리거만 함 */
static void cb_async_connect_result(void *user_data)
{
    (void)user_data;
    MEMDIAG_BEGIN();
    force_camera_list_redraw();
    force_sensor_list_redraw();
    MEMDIAG_END(TAG, "connect result redraw");
}

static void on_connect_result_event(void)
{
    ui_post(cb_async_connect_result, NULL);
}

/* 2026-09-19(사진목록 UI 로컬화) — 행의 LVGL user_data(void* 한 칸)에 (kind,seq)를 담아야
 * 하는데 kind는 항상 'M' 또는 'T' 둘 중 하나뿐이라 1비트로 충분 — 최상위 비트=kind, 나머지
 * 31비트=seq(최대 8자리 십진수라 27비트면 충분, 31비트는 넉넉한 여유). 이건 순수 위젯
 * 내부 조회용 스크래치일 뿐 외부로 노출되는 식별자가 아님(파일명 자체가 이미 kind+seq라
 * ID에 의미를 담는 것과는 다른 상황) */
static uint32_t pack_photo_id(uint8_t kind, uint32_t seq)
{
    return (seq & 0x7FFFFFFFu) | (kind == 'T' ? 0x80000000u : 0);
}
static void unpack_photo_id(uint32_t packed, uint8_t *out_kind, uint32_t *out_seq)
{
    *out_kind = (packed & 0x80000000u) ? 'T' : 'M';
    *out_seq  = packed & 0x7FFFFFFFu;
}

/* OnTap — 로컬 SD 읽기라 더 이상 진행팝업/캐시-도착 대기가 필요 없음(2026-09-19). 강조표시는
 * 여기서 바로 하고, set_selected_photo()가 판넬 갱신까지 동기로 끝냄 */
static void cb_photo_row_select(lv_event_t *e)
{
    uint32_t packed = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    lv_obj_t *row = lv_event_get_target(e);
    uint8_t kind; uint32_t seq;
    unpack_photo_id(packed, &kind, &seq);

    if (s_selected_row && s_selected_row != row) {
        lv_obj_set_style_bg_opa(s_selected_row, LV_OPA_TRANSP, 0);
    }
    lv_obj_set_style_bg_color(row, lv_palette_main(LV_PALETTE_BLUE), 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_30, 0);
    s_selected_row = row;

    set_selected_photo(kind, seq);
}

/* 2026-09-19 — 로컬 SD 삭제라 ESP-NOW 왕복/진행팝업 없음(CAM은 이제 삭제할 게 없음 —
 * SD가 CAM에 없으므로). require_active_or_report도 뺌: CAM 연결 여부와 무관하게 콘 자신의
 * 저장소를 지우는 것뿐이라 항상 가능해야 함 */
static void cb_photo_delete_confirm(void *ctx)
{
    uint32_t packed = (uint32_t)(uintptr_t)ctx;
    uint8_t kind; uint32_t seq;
    unpack_photo_id(packed, &kind, &seq);
    if (!s_has_selected_cam) return;

    photo_storage_delete(s_selected_cam_mac, kind, seq);
    if (s_has_selected_photo && s_selected_kind == kind && s_selected_seq == seq) {
        s_has_selected_photo = false;  /* 지금 보던 사진이 삭제됨 */
    }
    refresh_photo_list_ui(-1);
}

static void show_photo_delete_confirm(uint8_t kind, uint32_t seq)
{
    uint32_t packed = pack_photo_id(kind, seq);
    show_confirm_popup(ui_str(STR_MSG_DELETE_PHOTO_CONFIRM), MODAL_KIND_WARNING, cb_photo_delete_confirm, (void *)(uintptr_t)packed);
}

static void cb_photo_delete_btn(lv_event_t *e)
{
    uint32_t packed = (uint32_t)(uintptr_t)lv_event_get_user_data(e);
    uint8_t kind; uint32_t seq;
    unpack_photo_id(packed, &kind, &seq);
    show_photo_delete_confirm(kind, seq);
}

/* 목록 제목 옆 "N개 XX%" / "N Pics XX%" 라벨 — 언어 전환 시(refresh_lang_texts)와
 * 목록 갱신 시(refresh_photo_list_ui) 둘 다에서 다시 그려야 해서 분리(2026-08-04).
 * "개(Pic.)" 표기는 괄호 안이 영문 모드일 때만 쓰는 표기라는 뜻이었음(사용자 정정:
 * 한글모드="N개", 영문모드="N Pic.", 둘 다 같이 보이면 안 됨).
 * 2026-09-19 — CAM이 보고하던 자기 SD 사용량(photo_rx_list_get_sd_usage, CAM SD 제거로
 * 더 이상 의미 없음) 대신 콘 자신의 SD 사용량(refresh_storage_status_label과 동일 소스)으로
 * 교체, 개수는 이 카메라 폴더의 전체 개수(현재 페이지 개수가 아님) */
static void update_list_info_label(void)
{
    uint32_t total_count = s_has_selected_cam ? photo_storage_get_count(s_selected_cam_mac) : 0;
    bool en = (ui_lang_get() == UI_LANG_EN);
    char info_buf[32];
    storage_mgr_snapshot_t snap;
    storage_mgr_get_snapshot(&snap);  /* 2026-09-26 — SD 직접 조회 대신 RAM 값 */
    if (sd_storage_is_mounted() && snap.valid && snap.area[STORAGE_AREA_PICTURE].budget > 0) {
        /* 2026-10-01(할 일 T) — 사진 영역 사용률(요약의 Picture와 같은 값). 예전엔 SD 전체 사용률이었음 */
        const storage_area_usage_t *pic = &snap.area[STORAGE_AREA_PICTURE];
        unsigned pct = (unsigned)(pic->used * 100 / pic->budget);
        snprintf(info_buf, sizeof(info_buf), en ? "%u Pics  %u%%" : "%u개  %u%%", (unsigned)total_count, pct);
    } else {
        snprintf(info_buf, sizeof(info_buf), en ? "%u Pics" : "%u개", (unsigned)total_count);
    }
    lv_label_set_text(s_list_info_label, info_buf);
}

/* stats 탭의 페이지 이동버튼 갱신과 동일 관례(±1/±10 활성화, "현재/전체" 라벨) */
static void update_photo_page_nav(uint32_t page_index, uint32_t total_pages)
{
    char page_buf[32];
    snprintf(page_buf, sizeof(page_buf), ui_str(STR_STATS_PAGE_FMT),
             (unsigned long)(page_index + 1), (unsigned long)total_pages);
    lv_label_set_text(s_photo_page_label, page_buf);

    bool can_prev = (page_index + 1) < total_pages;  /* 더 오래된 페이지 있음 */
    bool can_next = (page_index > 0);                /* 더 최신 페이지 있음 */
    if (can_prev) lv_obj_remove_state(s_photo_prev_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_photo_prev_btn, LV_STATE_DISABLED);
    if (can_next) lv_obj_remove_state(s_photo_next_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_photo_next_btn, LV_STATE_DISABLED);
    if (can_prev) lv_obj_remove_state(s_photo_jump_prev_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_photo_jump_prev_btn, LV_STATE_DISABLED);
    if (can_next) lv_obj_remove_state(s_photo_jump_next_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_photo_jump_next_btn, LV_STATE_DISABLED);
}

/* select_index: 페이지 안(0-based)에서 이 인덱스의 행을 선택 표시(지금촬영 직후엔 0=최신 —
 * 이때 호출부가 s_photo_page_index도 0으로 리셋해둬야 함). -1이면 새 선택 없음(기존 선택
 * 모델 기준으로 강조표시만 복원).
 * 2026-09-19(SD 제거 재설계) — CAM에 목록을 요청하던 것을 콘 SD 로컬 읽기로 교체
 * (photo_storage_read_page), 페이지네이션도 stats 탭과 동일 패턴으로 추가 */
/* 2026-09-28(사용자 지시) — 사진 목록 행(행마다 LVGL 객체 4개 + 로컬 스타일, 20행이면 내부 RAM 약 21.6K)은
 * 카메라 팝업이 열려 있을 때만 만듦. 예전엔 캠이 연결돼 자동 선택만 돼도 숨겨진 목록을 채웠음(CAM에서 목록을
 * 받아오던 시절의 잔재). 팝업이 열리면 첫 페이지 맨 위(최신) 사진을 선택함(build_camera_tab) */
static void refresh_photo_list_ui(int select_index)
{
    if (!s_current_list) return;  /* PSRAM 할당 실패 시(극히 드묾) */
    if (!s_camera_popup) {
        if (lv_obj_get_child_count(s_photo_list) > 0) {
            lv_indev_reset(NULL, s_photo_list);
            lv_obj_clean(s_photo_list);
        }
        s_selected_row = NULL;
        return;
    }
    if (!s_has_selected_cam) {
        s_current_list_count = 0;
        lv_indev_reset(NULL, s_photo_list);
        lv_obj_clean(s_photo_list);
        s_selected_row = NULL;
        update_list_info_label();
        update_photo_page_nav(0, 1);
        return;
    }

    MEMDIAG_BEGIN();
    uint32_t total = photo_storage_get_count(s_selected_cam_mac);
    uint32_t total_pages = (total + PHOTO_LIST_PAGE_SIZE - 1) / PHOTO_LIST_PAGE_SIZE;
    if (total_pages == 0) total_pages = 1;
    if (s_photo_page_index + 1 > total_pages) s_photo_page_index = total_pages - 1;  /* 삭제로
                                                                                          페이지 수가
                                                                                          줄었을 때 보정 */

    s_current_list_count = (int)photo_storage_read_page(s_selected_cam_mac, s_photo_page_index,
                                                          PHOTO_LIST_PAGE_SIZE, s_current_list,
                                                          PHOTO_LIST_PAGE_SIZE);
    MEMDIAG_END(TAG, "photo list: SD count+read_page (%d items)", s_current_list_count);
    update_list_info_label();
    update_photo_page_nav(s_photo_page_index, total_pages);

    lv_indev_reset(NULL, s_photo_list);
    lv_obj_clean(s_photo_list);
    /* 뷰 캐시(행 객체 포인터)만 리셋 — 선택 모델은 목록이 다시 그려져도 그대로 유지,
     * 아래 루프에서 강조표시만 다시 그림(2026-08-02) */
    s_selected_row = NULL;

    if (s_current_list_count == 0) {
        /* 2026-08-21 버그수정 — 목록이 0개가 되면(전체삭제 등) 선택 모델/미리보기도 같이
         * 비워야 하는데 예전엔 여기서 빈 목록 표시만 하고 끝나서, 전체삭제 후에도 미리보기
         * 판넬에 마지막으로 보던 사진이 그대로 남아있는 버그가 있었음(reset_camera_ui_state()
         * 에는 있던 정리 로직이 여기만 빠짐) */
        s_has_selected_photo = false;
        if (s_photo_image) {
            lv_obj_clean(s_photo_box);
            s_photo_image = NULL;
            s_camera_photo_label = lv_label_create(s_photo_box);
            lv_label_set_text(s_camera_photo_label, ui_str(STR_PANEL_NO_PHOTO_YET));
            lv_obj_set_style_text_font(s_camera_photo_label, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_set_style_text_color(s_camera_photo_label, lv_palette_main(LV_PALETTE_GREY), 0);
        }

        lv_obj_t *empty_lbl = lv_label_create(s_photo_list);
        lv_label_set_text(empty_lbl, ui_str(STR_LIST_EMPTY));
        lv_obj_set_style_text_font(empty_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_text_color(empty_lbl, lv_palette_main(LV_PALETTE_GREY), 0);
        return;
    }

    size_t _rows_before = MEMDIAG_HEAP();
    for (int i = 0; i < s_current_list_count; i++) {
        lv_obj_t *row = lv_obj_create(s_photo_list);
        lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_style_pad_hor(row, 4, 0);      /* 기본 lv_obj 패딩 제거 — 리스트 박스 꽉 채움 */
        lv_obj_set_style_pad_ver(row, 6, 0);      /* 세로만 살짝 더 — 행 높이 ~20% 키움(2026-08-01, 사용자 지시) */
        lv_obj_set_style_radius(row, 0, 0);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);

        uint32_t packed = pack_photo_id(s_current_list[i].kind, s_current_list[i].seq);
        lv_obj_add_event_cb(row, cb_photo_row_select, LV_EVENT_CLICKED, (void *)(uintptr_t)packed);
        /* 2026-09-04(웹 합성용, project_cntl_web_full_ui_injection_design 참고) — 이벤트
         * 콜백의 user_data는 공개 API로 못 읽어서(lv_event_dsc_t가 불투명), 위젯 자체의
         * 범용 user_data 슬롯에 별도로 매담 — 강조표시 로직과는 무관 */
        lv_obj_set_user_data(row, (void *)(uintptr_t)packed);

        /* 목록 번호는 콘 SD의 실제 파일명(kind+seq)을 그대로 보여줌(2026-08-01, 사용자
         * 지시의 정신을 유지 — 중간 삭제 시 번호가 밀리지 않게). 촬영시각은 파일의 SD 저장
         * 시각(FAT mtime) */
        time_t t = (time_t)s_current_list[i].mtime;
        struct tm tm_buf;
        localtime_r(&t, &tm_buf);
        char time_buf[24];
        strftime(time_buf, sizeof(time_buf), "%m-%d %H:%M:%S", &tm_buf);

        char buf[56];
        snprintf(buf, sizeof(buf), "%c%08u  %s (%uKB)",
                 (char)s_current_list[i].kind, (unsigned)s_current_list[i].seq, time_buf,
                 (unsigned)(s_current_list[i].file_size / 1024));

        lv_obj_t *label = lv_label_create(row);
        lv_label_set_text(label, buf);
        lv_obj_set_style_text_font(label, ui_font_get(UI_FONT_SIZE_18), 0);

        /* 삭제 버튼 — LVGL 기본 버튼 패딩이 터치용으로 커서 행 높이 전체가 이 버튼
         * 크기에 끌려 부풀어 있었음(row는 LV_SIZE_CONTENT라 가장 큰 자식에 맞춰짐).
         * 패딩을 줄여서 행 높이를 텍스트 기준으로 자연스럽게 줄임(2026-08-01, 사용자 지적) */
        lv_obj_t *del_btn = lv_button_create(row);
        lv_obj_set_style_pad_hor(del_btn, 8, 0);
        lv_obj_set_style_pad_ver(del_btn, 2, 0);
        lv_obj_add_event_cb(del_btn, cb_photo_delete_btn, LV_EVENT_CLICKED, (void *)(uintptr_t)packed);
        lv_obj_t *del_lbl = lv_label_create(del_btn);
        lv_label_set_text(del_lbl, LV_SYMBOL_TRASH);

        if (i == select_index) {
            /* 새로운 선택(예: 지금촬영 직후 최신 항목) — set_selected_photo()가 판넬 갱신까지
             * 동기로 끝냄(로컬 SD 읽기라 더 이상 "선택"과 "가져오기"를 lv_async_call로
             * 나눌 이유가 없음 — ESP-NOW 왕복이던 시절의 팝업-중첩 회피용 설계였음) */
            set_selected_photo(s_current_list[i].kind, s_current_list[i].seq);
            lv_obj_set_style_bg_color(row, lv_palette_main(LV_PALETTE_BLUE), 0);
            lv_obj_set_style_bg_opa(row, LV_OPA_30, 0);
            s_selected_row = row;
        } else if (s_has_selected_photo && s_current_list[i].kind == s_selected_kind &&
                   s_current_list[i].seq == s_selected_seq) {
            /* 이미 선택돼 있던(모델 기준) 항목이 목록 재구성으로 다시 그려진 것뿐 —
             * 강조표시(뷰)만 모델에 맞춰 복원, 재요청은 안 함(2026-08-02) */
            lv_obj_set_style_bg_color(row, lv_palette_main(LV_PALETTE_BLUE), 0);
            lv_obj_set_style_bg_opa(row, LV_OPA_30, 0);
            s_selected_row = row;
        }
    }
    size_t _rows_after = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG photo list: %d rows: internal %u -> %u (used %d)", s_current_list_count,
             (unsigned)_rows_before, (unsigned)_rows_after, (int)_rows_before - (int)_rows_after);
}

static void photo_prev_page_cb(lv_event_t *e)
{
    (void)e;
    if (!s_has_selected_cam) return;
    uint32_t total = photo_storage_get_count(s_selected_cam_mac);
    uint32_t total_pages = (total + PHOTO_LIST_PAGE_SIZE - 1) / PHOTO_LIST_PAGE_SIZE;
    if (s_photo_page_index + 1 < total_pages) s_photo_page_index++;
    refresh_photo_list_ui(-1);
}

static void photo_next_page_cb(lv_event_t *e)
{
    (void)e;
    if (s_photo_page_index > 0) s_photo_page_index--;
    refresh_photo_list_ui(-1);
}

static void photo_jump_prev_page_cb(lv_event_t *e)
{
    (void)e;
    if (!s_has_selected_cam) return;
    uint32_t total = photo_storage_get_count(s_selected_cam_mac);
    uint32_t total_pages = (total + PHOTO_LIST_PAGE_SIZE - 1) / PHOTO_LIST_PAGE_SIZE;
    if (total_pages == 0) total_pages = 1;
    s_photo_page_index += STATS_JUMP_PAGE_COUNT;  /* stats 탭과 동일 관례(10페이지씩) 재사용 */
    if (s_photo_page_index + 1 > total_pages) s_photo_page_index = total_pages - 1;
    refresh_photo_list_ui(-1);
}

static void photo_jump_next_page_cb(lv_event_t *e)
{
    (void)e;
    s_photo_page_index = (s_photo_page_index > STATS_JUMP_PAGE_COUNT) ? s_photo_page_index - STATS_JUMP_PAGE_COUNT : 0;
    refresh_photo_list_ui(-1);
}

/* 2026-10-17 내부 RAM — esp_new_jpeg의 내부 할당 함수 대체(링커 --wrap, main/CMakeLists.txt). 원본은 내부 RAM 우선·PSRAM
 * 대체였는데(디스어셈블로 확인 — heap_caps_calloc_prefer / heap_caps_aligned_calloc 두 번), 순서만 뒤집어 PSRAM 우선.
 * 해제는 라이브러리의 jpeg_free/jpeg_free_align(heap_caps_free)이 그대로 함 */
void *__wrap_jpeg_calloc_inner(size_t size);
void *__wrap_jpeg_calloc_align_inner(size_t size, int aligned);

void *__wrap_jpeg_calloc_inner(size_t size)
{
    return heap_caps_calloc_prefer(1, size, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

void *__wrap_jpeg_calloc_align_inner(size_t size, int aligned)
{
    void *p = heap_caps_aligned_calloc((size_t)aligned, 1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) p = heap_caps_aligned_calloc((size_t)aligned, 1, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    return p;
}

/* 압축 JPEG를 target_w x target_h 근사치로 축소 디코드해서 out_buf(호출부가 미리 잡아둔
 * 고정 버퍼, 용량 out_cap)에 채움 — RGB565, LVGL 자동 디코더(esp_lv_decoder)는 scale 옵션이
 * 없어서 esp_jpeg_dec를 직접 부름(2026-08-01). scale이 8의 배수 제약이라 실제 디코드된
 * 크기가 요청값과 다를 수 있어서 out_w/out_h로 같이 돌려줌.
 * 예전엔 이 함수가 매번 jpeg_calloc_align으로 새로 할당했는데, 판넬/뷰어 둘 다 목표
 * 해상도가 고정이라 그럴 필요가 없고, 오히려 반복되는 free+malloc이 압축본 캐시 슬롯들과
 * 뒤섞이며 PSRAM을 조각내서 이 malloc 자체가 실패하는 원인이 됐음(recv 버퍼를 고정 크기로
 * 바꾼 것과 동일한 문제 — photo_rx.c 참고). 이제 버퍼는 호출부 소유, 여기선 안 잡고
 * 안 해제함 — 성공하면 true. */
static bool decode_jpeg_scaled(const uint8_t *jpeg_data, size_t jpeg_len,
                                uint16_t target_w, uint16_t target_h,
                                uint8_t *out_buf, size_t out_cap,
                                uint16_t *out_w, uint16_t *out_h, size_t *out_len)
{
    jpeg_dec_config_t config = DEFAULT_JPEG_DEC_CONFIG();
    config.output_type  = JPEG_PIXEL_FORMAT_RGB565_LE;
    config.scale.width   = target_w;
    config.scale.height  = target_h;

    jpeg_dec_handle_t dec = NULL;
    if (jpeg_dec_open(&config, &dec) != JPEG_ERR_OK || !dec) {
        ESP_LOGW(TAG, "jpeg_dec_open failed");
        return false;
    }

    jpeg_dec_io_t io = { .inbuf = (uint8_t *)jpeg_data, .inbuf_len = (int)jpeg_len };
    jpeg_dec_header_info_t info = { 0 };
    if (jpeg_dec_parse_header(dec, &io, &info) != JPEG_ERR_OK) {
        ESP_LOGW(TAG, "jpeg_dec_parse_header failed");
        jpeg_dec_close(dec);
        return false;
    }

    int outbuf_len = 0;
    if (jpeg_dec_get_outbuf_len(dec, &outbuf_len) != JPEG_ERR_OK || outbuf_len <= 0) {
        ESP_LOGW(TAG, "jpeg_dec_get_outbuf_len failed");
        jpeg_dec_close(dec);
        return false;
    }
    if ((size_t)outbuf_len > out_cap) {
        ESP_LOGE(TAG, "Decoded size exceeds fixed buffer (%d > %u bytes)", outbuf_len, (unsigned)out_cap);
        jpeg_dec_close(dec);
        return false;
    }
    io.outbuf = out_buf;

    if (jpeg_dec_process(dec, &io) != JPEG_ERR_OK) {
        ESP_LOGW(TAG, "jpeg_dec_process failed");
        jpeg_dec_close(dec);
        return false;
    }
    jpeg_dec_close(dec);

    *out_w   = (config.scale.width  != 0) ? config.scale.width  : info.width;
    *out_h   = (config.scale.height != 0) ? config.scale.height : info.height;
    *out_len = (size_t)outbuf_len;
    return true;
}

/* 디코드된 RGB565 픽셀버퍼를 lv_image_dsc_t에 채움(이미 디코드된 원시 픽셀이라 LVGL
 * 자동 디코더를 안 거침 — header.cf를 명시해야 함). header.magic도 반드시 채워야 함 —
 * LVGL 내장 lv_bin_decoder가 magic != LV_IMAGE_HEADER_MAGIC이면 크래시/에러 없이 그냥
 * 조용히 그리기를 거부함(2026-08-01 실기에서 확인: 판넬 미리보기가 안 뜨는데 로그도
 * 전혀 안 남던 원인) */
static void fill_rgb565_dsc(lv_image_dsc_t *dsc, uint8_t *pixel_buf, uint16_t w, uint16_t h, size_t len)
{
    memset(dsc, 0, sizeof(*dsc));
    dsc->header.magic  = LV_IMAGE_HEADER_MAGIC;
    dsc->header.cf     = LV_COLOR_FORMAT_RGB565;
    dsc->header.w      = w;
    dsc->header.h      = h;
    dsc->header.stride = (uint32_t)w * 2;
    dsc->data          = pixel_buf;
    dsc->data_size      = len;
}

#define PHOTO_PANEL_DECODE_W 320
#define PHOTO_PANEL_DECODE_H 240

/* 2026-09-19(사진목록 UI 로컬화) — 선택된 (kind,seq)를 콘 SD에서 통째로 읽어(s_photo_raw_buf,
 * 웹의 "원본 그대로 보기"가 그대로 재사용 — ui_main_get_selected_photo_raw 참고) 판넬 크기로
 * 디코드해서 대시보드 썸네일(s_photo_box)에 반영. 파일이 없으면(삭제 직후 등) 조용히 무시 */
static void display_photo(uint8_t kind, uint32_t seq)
{
    if (!s_photo_jpeg_buf) {
        ESP_LOGE(TAG, "display_photo: no buffer (initial alloc failed?)");
        return;
    }
    if (!s_has_selected_cam) return;

    /* 2026-10-20 — 원본은 사진 크기만큼만, 디코드 동안만(위 PHOTO_RAW_BUF_CAP 주석) */
    size_t photo_size = 0;
    if (!photo_storage_get_size(s_selected_cam_mac, kind, seq, &photo_size) || photo_size == 0 || photo_size > PHOTO_RAW_BUF_CAP) {
        ESP_LOGW(TAG, "display_photo: no photo or bad size %u (kind=%c seq=%u)", (unsigned)photo_size, (char)kind, (unsigned)seq);
        return;
    }
    uint8_t *raw = heap_caps_malloc(photo_size, MALLOC_CAP_SPIRAM);
    if (!raw) {
        ESP_LOGE(TAG, "display_photo: raw buffer alloc failed (%u bytes)", (unsigned)photo_size);
        return;
    }
    size_t jpeg_len = 0;
    if (!photo_storage_read_file(s_selected_cam_mac, kind, seq, raw, photo_size, &jpeg_len)) {
        ESP_LOGW(TAG, "display_photo: SD read failed (kind=%c seq=%u)", (char)kind, (unsigned)seq);
        ESP_LOGD(TAG, "DISPLAY read MISS kind=%c seq=%u", (char)kind, (unsigned)seq);
        heap_caps_free(raw);
        return;
    }
    ESP_LOGD(TAG, "DISPLAY kind=%c seq=%u jpeg_len=%u", (char)kind, (unsigned)seq, (unsigned)jpeg_len);

    uint16_t w = 0, h = 0;
    size_t pixel_len = 0;
    bool decoded = decode_jpeg_scaled(raw, jpeg_len, PHOTO_PANEL_DECODE_W, PHOTO_PANEL_DECODE_H,
                                      s_photo_jpeg_buf, PHOTO_PANEL_BUF_CAP, &w, &h, &pixel_len);
    heap_caps_free(raw);
    if (!decoded) {
        ESP_LOGE(TAG, "display_photo: decode_jpeg_scaled failed (kind=%c seq=%u)", (char)kind, (unsigned)seq);
        ui_log_add_err(UI_ERR_DECODE_FAIL, "Photo display failed (decode) kind=%c seq=%u", (char)kind, (unsigned)seq);
        return;
    }
    ESP_LOGD(TAG, "DISPLAY decode OK kind=%c seq=%u w=%u h=%u", (char)kind, (unsigned)seq, w, h);

    fill_rgb565_dsc(&s_photo_dsc, s_photo_jpeg_buf, w, h, pixel_len);
    /* 버퍼 내용은 바뀌었지만 &s_photo_dsc 주소는 고정이라, LVGL의 이미지 캐시가 그 주소를
     * 키로 삼아 예전 사진을 그대로 다시 그리는 버그가 있었음(2026-08-01 실기 확인) —
     * 매번 갱신 전에 캐시를 무효화해야 함 */
    lv_image_cache_drop(&s_photo_dsc);

    if (!s_photo_image) {
        lv_obj_clean(s_photo_box);  /* "사진 없음" 플레이스홀더 라벨 제거 */
        s_camera_photo_label = NULL;  /* 방금 지워짐 — refresh_lang_texts()가 참조하지 않게 */
        s_photo_image = lv_image_create(s_photo_box);
        lv_obj_set_size(s_photo_image, LV_PCT(100), LV_PCT(100));
        lv_image_set_inner_align(s_photo_image, LV_IMAGE_ALIGN_CONTAIN);
    }
    lv_image_set_src(s_photo_image, &s_photo_dsc);
}

/* ════════════════════════════════════════════════════════════
 * CAM(추후 SENS) 진행 팝업 공용 틀 — 오버레이 + "취소" 버튼(언제든 닫기) + 200ms 폴링
 * 타이머 + 완료시 자동 닫힘. 지금촬영/모두지우기 등 CAM과 통신하며 단계를 보여주는 모든
 * 흐름이 공유(2026-08-01) — 호출부는 tick_fn만 공급: box 안에 자기 stage 라벨을 채우고,
 * true를 반환하면 완료로 보고 팝업이 자동으로 닫힘. "취소"는 로컬 UI만 닫을 뿐 CAM에
 * 보낸 요청 자체를 취소하지는 않음(이 프로토콜에 그런 abort 메시지가 없음) — CAM은 계속
 * 처리하고 응답이 오면 photo_rx 쪽 상태는 갱신되지만 화면에 반영은 안 됨.
 * ════════════════════════════════════════════════════════════ */
typedef bool (*progress_tick_fn_t)(lv_obj_t *box);  /* true=완료, 팝업 자동 닫힘 */

/* CAM 응답을 무한정 기다리지 않기 위한 공용 타임아웃 — 지금촬영/모두지우기/사진가져오기가
 * 전부 이 값을 씀(각자 계산 기준은 다를 수 있음: 총 경과시간 vs 마지막 진행 이후 경과시간).
 * 2026-08-10 — 고정 8초였던 걸 "응답성" 설정에 맞춰 늘어나게 바꿈: CAM이 정상적으로(버그
 * 아님) 딥슬립 중이었을 때 명령이 도착하면 node_request.c도 이제 응답성 예산만큼 재시도하는데,
 * 이 값이 그보다 짧게 고정돼 있으면 실제 재시도가 아직 끝나기도 전에 팝업이 먼저 NORESPONSE로
 * 포기해버려서 node_request.c 쪽 수정이 무의미해짐(실사용 중 3006 반복으로 발견). 같은
 * 30초 상한/여유마진 원칙을 여기서도 그대로 재사용(node_request.c의 TX_RESPONSE_BUDGET_CAP_SEC/
 * TX_WAKE_MARGIN_MS와 값 동기화 — 두 곳 중 하나만 바뀌면 다시 어긋나므로 값 바꿀 땐 같이) */
static uint32_t cam_response_timeout_ms(void)
{
    uint32_t sec = device_config_get_response_interval_sec();
    if (sec > 30U) sec = 30U;  /* 최대절전(30분) 티어는 팝업을 30분간 띄워둘 수 없어 상한 적용 */
    return sec * 1000U + 3000U;  /* +3초: CAM 웨이크 후 페어링 핸드셰이크 여유 */
}

static lv_obj_t          *s_progress_popup_overlay = NULL;
static lv_obj_t          *s_progress_popup_box = NULL;
static lv_timer_t        *s_progress_popup_timer = NULL;
static progress_tick_fn_t s_progress_tick_fn = NULL;
static lv_obj_t          *s_progress_popup_cancel_btn = NULL;
static lv_obj_t          *s_progress_popup_status_lbl = NULL;  /* "취소" 눌렀을 때만 보이는
                                                                    상태 문구 — 버튼 자체 텍스트는
                                                                    안 바뀜(2026-08-09, 버튼 폭
                                                                    고정 후 긴 문구가 삐져나오던
                                                                    문제 수정) */
static bool               s_progress_popup_cancel_requested = false;

static void close_progress_popup(void)
{
    if (s_progress_popup_timer) {
        lv_timer_delete(s_progress_popup_timer);
        s_progress_popup_timer = NULL;
    }
    if (s_progress_popup_overlay) {
        lv_obj_delete(s_progress_popup_overlay);
        s_progress_popup_overlay = NULL;
    }
    s_progress_popup_box = NULL;
    s_progress_tick_fn = NULL;
    s_progress_popup_cancel_btn = NULL;
    s_progress_popup_status_lbl = NULL;
    s_progress_popup_cancel_requested = false;
    resume_bg_timers();
}

/* "취소"는 먹통 방지를 위한 심리적 안전장치로만 남기고, 실제 거래(CAM으로 보낸 요청)는
 * 취소할 방법이 프로토콜에 없어서 그대로 계속 진행됨(2026-08-05, 사용자 지시) — 예전엔
 * 여기서 바로 close_progress_popup()을 불러서 모달/배경타이머를 즉시 풀어버렸는데, 그
 * 직후 사용자가 다른 항목을 선택하면 아직 끝나지 않은 이전 요청의 뒤늦은 응답이 새
 * 선택 위에 잘못 표시되는 경쟁 상태로 이어짐(실기에서 재현: "선택한 사진과 다른 사진이
 * 보임"). 이제는 라벨/버튼만 "종료 대기 중"으로 바꾸고 모달은 유지 — 각 흐름의
 * tick_fn이 실제 완료(READY/ERROR)나 자체 타임아웃(cam_response_timeout_ms())을 만나
 * true를 반환할 때만 진짜로 닫힘(아래 progress_popup_tick, 안 건드림) — 그래서 무한정
 * 막히진 않고 상한이 있음 */
static void cb_progress_popup_cancel(lv_event_t *e)
{
    (void)e;
    if (s_progress_popup_cancel_requested) return;  /* 중복 클릭 무시 */
    s_progress_popup_cancel_requested = true;
    if (s_progress_popup_cancel_btn) lv_obj_add_state(s_progress_popup_cancel_btn, LV_STATE_DISABLED);
    if (s_progress_popup_status_lbl) {
        lv_label_set_text(s_progress_popup_status_lbl, ui_str(STR_STATUS_CANCEL_PENDING));
        lv_obj_remove_flag(s_progress_popup_status_lbl, LV_OBJ_FLAG_HIDDEN);
    }
}

static void progress_popup_tick(lv_timer_t *t)
{
    (void)t;
    if (s_progress_tick_fn && s_progress_tick_fn(s_progress_popup_box)) {
        close_progress_popup();
    }
}

/* box를 반환 — 호출부가 여기에 자기 stage 라벨을 채운 뒤 반드시 start_progress_popup()을
 * 마지막으로 호출해서 취소 버튼(라벨들 아래로 와야 함)+타이머를 붙여야 함 */
static lv_obj_t *show_progress_popup(progress_tick_fn_t tick_fn)
{
    /* 2026-08-21 재진입 가드 — 이전엔 팝업이 이미 떠 있어도 그냥 새로 만들어서 전역
     * 단일슬롯(s_progress_popup_overlay 등)을 덮어썼음. 그러면 이전 오버레이 객체가
     * 화면엔 남아있는데 코드에서는 참조를 잃어 다시는 못 닫는 유령 모달이 되고, 이게
     * 전체화면을 덮은 채 터치를 영구히 막아버림(연결해제 버튼조차 안 눌리는 사고로
     * 실기에서 확인, XCLK 저속 설정으로 CAM 응답이 느려지며 팝업들이 겹쳐 트리거되면서
     * 재현됨) — 새 팝업을 열기 전에 이전 것부터 강제로 닫는다 */
    if (s_progress_popup_overlay) {
        close_progress_popup();
    }
    lv_obj_t *box = create_modal();  /* pause_bg_timers()도 여기서 같이 됨 */
    create_modal_title(box, STR_TITLE_PROGRESS, MODAL_KIND_NORMAL);
    s_progress_popup_overlay = lv_obj_get_parent(box);
    s_progress_popup_box = box;
    s_progress_tick_fn = tick_fn;
    s_progress_popup_cancel_requested = false;
    return box;
}

static void start_progress_popup(lv_obj_t *box)
{
    s_progress_popup_status_lbl = lv_label_create(box);
    lv_label_set_text(s_progress_popup_status_lbl, "");
    lv_obj_set_style_text_font(s_progress_popup_status_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_flag(s_progress_popup_status_lbl, LV_OBJ_FLAG_HIDDEN);  /* 취소 누르기 전엔 숨김 */

    lv_obj_t *btn_row = create_modal_btn_row(box);
    s_progress_popup_cancel_btn = add_modal_button(btn_row, STR_BTN_CANCEL, cb_progress_popup_cancel, NULL);
    s_progress_popup_timer = lv_timer_create(progress_popup_tick, 200, NULL);
}

static void set_stage_label(lv_obj_t **labels, int idx, ui_str_id_t str_id, lv_color_t color)
{
    lv_label_set_text(labels[idx], ui_str(str_id));
    lv_obj_set_style_text_color(labels[idx], color, 0);
}

/* ════════════════════════════════════════════════════════════
 * 지금촬영 진행 팝업 — 1.명령전달 2.촬영결과 3.목록갱신. 모두지우기와 동일 원칙: 2단계
 * (촬영성공/실패/무응답) 결과가 뭐든 3단계(목록 재조회)는 항상 실행하고, 그것마저
 * 타임아웃되면 "상태 확인 불가"만 보여줌(2026-08-01 — 예전엔 촬영 성공 시 CAM이 사진을
 * 자동 전송하는 4단계가 있었는데, 느리고 실기에서 자주 실패해서 팝업이 안 끝나는 문제가
 * 반복돼 촬영과 전송을 분리함. 사진을 실제로 보려면 목록에서 선택 — cb_photo_row_select
 * 아래 참고) */
typedef enum {
    CAPTURE_POPUP_STAGE_WAIT_RESULT = 0,
    CAPTURE_POPUP_STAGE_WAIT_UPLOAD = 1,
} capture_popup_stage_t;

static capture_popup_stage_t   s_capture_popup_stage;
static uint32_t                s_capture_popup_stage_start_ms;
static esp_now_capture_stage_t s_capture_last_seen_stage;  /* 전환 감지용(2026-08-21) — 아래 참고 */

/* 2026-08-21 핸드셰이크 재설계(project_cntl_cam_capture_now_handshake_redesign 메모리 참고) —
 * 하드웨어 동작(카메라 초기화/실촬영)이 끼는 대기만 이 고정예산을 쓰고, 순수 무선 왕복뿐인
 * 구간(접수 확인, "초기화 필요/촬영 시작" 신호 자체를 받는 것)은 기존 cam_response_timeout_ms()
 * (응답성 설정 기반)를 그대로 씀. XCLK를 낮추면 리드아웃이 느려지는 걸 감안해 넉넉히 잡음 —
 * 응답성 티어와 무관한 값이라는 게 핵심(예전 버그: 무선용 타이머 하나를 하드웨어 대기에도
 * 재사용해서 XCLK를 낮추면 4004가 오탐됐음, 사용자 지적: "네 코드 스타일 문제야") */
#define CAM_CAPTURE_HW_TIMEOUT_MS 15000

static uint32_t capture_stage_timeout_ms(esp_now_capture_stage_t stage)
{
    if (stage == PHOTO_RX_CAPTURE_STAGE_INIT_NEEDED || stage == PHOTO_RX_CAPTURE_STAGE_CAPTURING) {
        return CAM_CAPTURE_HW_TIMEOUT_MS;
    }
    return cam_response_timeout_ms();
}

static bool capture_popup_tick_fn(lv_obj_t *box)
{
    (void)box;
    lv_color_t grey  = lv_palette_main(LV_PALETTE_GREY);
    lv_color_t green = lv_palette_main(LV_PALETTE_GREEN);
    lv_color_t red   = lv_palette_main(LV_PALETTE_RED);

    if (s_capture_popup_stage == CAPTURE_POPUP_STAGE_WAIT_RESULT) {
        esp_now_capture_stage_t stage = photo_rx_get_capture_stage();

        if (stage != s_capture_last_seen_stage) {
            /* 단계가 바뀔 때마다 그 시점부터 새 예산 시작(전체삭제의 RECEIVED/WAIT_DONE
             * 분리와 동일 원칙을 모든 전환으로 일반화) — 카메라 초기화가 필요 없으면
             * INIT_NEEDED/INIT_DONE은 아예 안 와서 이 라벨들 자체가 안 보임(건너뛰기) */
            s_capture_last_seen_stage = stage;
            s_capture_popup_stage_start_ms = lv_tick_get();
            switch (stage) {
                case PHOTO_RX_CAPTURE_STAGE_ACKED:
                    set_stage_label(s_capture_stage_label, 0, STR_CAPTURE_STAGE1_DONE, green);
                    break;
                case PHOTO_RX_CAPTURE_STAGE_INIT_NEEDED:
                    set_stage_label(s_capture_stage_label, 1, STR_CAPTURE_STAGE2_INIT_NEEDED, grey);
                    break;
                case PHOTO_RX_CAPTURE_STAGE_INIT_DONE:
                    set_stage_label(s_capture_stage_label, 1, STR_CAPTURE_STAGE2_INIT_DONE, green);
                    break;
                case PHOTO_RX_CAPTURE_STAGE_CAPTURING:
                    set_stage_label(s_capture_stage_label, 1, STR_CAPTURE_STAGE2_CAPTURING, grey);
                    break;
                default:
                    break;
            }
        }

        bool resolved  = (stage == PHOTO_RX_CAPTURE_STAGE_CAPTURED || stage == PHOTO_RX_CAPTURE_STAGE_CAPTURE_FAILED);
        bool timedout  = !resolved && lv_tick_elaps(s_capture_popup_stage_start_ms) > capture_stage_timeout_ms(stage);
        if (!resolved && !timedout) return false;

        if (!resolved && stage == PHOTO_RX_CAPTURE_STAGE_SENT) {
            /* 2026-09-26(사용자 설계 — 자고 있는 캠에 명령을 줄 수 없으니 기다리지 않음) — 아직 캠이 접수도
             * 안 한 상태면 요청은 CASK 큐에서 다음 접속을 기다리는 중(없어지지 않음, 캠이 깨면 촬영하고 사진은
             * cb_async_photo_result로 들어옴) — 에러가 아니라 안내만 하고 닫음. 카메라 목록 행의 "대기 N"으로도 보임 */
            show_toast(ui_str(STR_CAPTURE_QUEUED_TOAST), lv_palette_main(LV_PALETTE_ORANGE));
            ui_log_add("Capture now queued - CAM will shoot on next wake");
            photo_rx_capture_stage_clear();
            return true;
        }
        if (!resolved) {
            /* 진짜 무응답 — CAM과 통신 자체가 안 되는 상태라 이어서 목록을 확인해봤자
             * 똑같이 타임아웃될 뿐이라 의미 없음(2026-08-02, 사용자 지적: "응답이 없는데
             * 목록 갱신 중은 왜 하는거야?"). 여기서 바로 닫음.
             * 라벨에 NORESPONSE를 써도 이 함수가 true를 반환하는 즉시 progress_popup_tick이
             * 같은 틱 안에서 팝업을 지워버려서 화면엔 실제로 한 번도 안 그려짐(2026-08-02,
             * 사용자 지적: "그냥 대기 프로그레스만 돌다가 닫혀") — ui_log_add_err의
             * 토스트/경고아이콘이 실제 사용자에게 보이는 유일한 통보 경로라 반드시 호출 */
            set_stage_label(s_capture_stage_label, 1, STR_CAPTURE_STAGE2_NORESPONSE, red);
            ui_log_add_err(UI_ERR_CAPTURE_NORESPONSE, "Manual shot request: no CAM response (timeout, last stage=%d)", (int)stage);
            return true;
        }

        bool ok = (stage == PHOTO_RX_CAPTURE_STAGE_CAPTURED);
        set_stage_label(s_capture_stage_label, 0, STR_CAPTURE_STAGE1_DONE, green);
        set_stage_label(s_capture_stage_label, 1, ok ? STR_CAPTURE_STAGE2_SUCCESS : STR_CAPTURE_STAGE2_FAILED,
                         ok ? green : red);
        photo_rx_capture_stage_clear();

        /* 2단계가 성공이든 실패든(무응답은 위에서 이미 처리하고 끝났음) 콘에 실제로
         * 도착하는지는 별도로 기다림 — 촬영 성공과 전송 완료는 다른 단계(2026-09-19: CAM이
         * 찍은 사진을 콘에 푸시하는 별도 ESP-NOW 전송이 뒤따름, 아래 WAIT_UPLOAD 참고).
         * 실패 응답이어도 혹시 CAM이 이전 사진을 들고 있을 수 있어 그대로 기다림 */
        s_capture_popup_stage = CAPTURE_POPUP_STAGE_WAIT_UPLOAD;
        s_capture_popup_stage_start_ms = lv_tick_get();
        set_stage_label(s_capture_stage_label, 2, STR_CAPTURE_STAGE3_PROGRESS, grey);
        return false;
    }

    /* CAPTURE_POPUP_STAGE_WAIT_UPLOAD — 2026-09-19(SD 제거 재설계) — 예전엔 여기서 CAM에게
     * 목록을 다시 물었지만, 이제 CAM은 찍은 사진을 스스로 콘에 푸시하므로(photo_rx.c의
     * handle_done()이 photo_storage_save()까지 동기로 끝냄) 그 도착(READY)만 기다렸다가
     * 로컬 목록을 새로고침하면 됨 — ESP-NOW 왕복이 하나 통째로 없어짐.
     * cb_async_photo_result()가 이 팝업이 떠 있는 동안은 이 상태 소비를 양보하므로
     * (capture_popup_is_active() 참고) 여기서 직접 소비함 */
    photo_rx_state_t pst = photo_rx_get_state();
    if (pst == PHOTO_RX_STATE_READY) {
        photo_rx_ready_ack();
        s_photo_page_index = 0;  /* 방금 찍은 게 최신이니 첫 페이지로 */
        refresh_photo_list_ui(0);  /* 페이지 안 0번째 = 최신 */
        set_stage_label(s_capture_stage_label, 2, STR_CAPTURE_STAGE3_DONE, green);
        return true;
    }
    if (pst == PHOTO_RX_STATE_ERROR) {
        photo_rx_clear();
        set_stage_label(s_capture_stage_label, 2, STR_CAPTURE_STAGE3_UNKNOWN, red);
        return true;
    }
    if (lv_tick_elaps(s_capture_popup_stage_start_ms) > cam_response_timeout_ms()) {
        set_stage_label(s_capture_stage_label, 2, STR_CAPTURE_STAGE3_UNKNOWN, red);
        return true;
    }
    return false;
}

static bool capture_popup_is_active(void)
{
    return s_progress_tick_fn == capture_popup_tick_fn;
}

static void show_capture_popup(void)
{
    s_capture_popup_stage = CAPTURE_POPUP_STAGE_WAIT_RESULT;
    s_capture_popup_stage_start_ms = lv_tick_get();
    s_capture_last_seen_stage = PHOTO_RX_CAPTURE_STAGE_SENT;

    lv_obj_t *box = show_progress_popup(capture_popup_tick_fn);

    for (int i = 0; i < 3; i++) {
        s_capture_stage_label[i] = lv_label_create(box);
        lv_obj_set_style_text_font(s_capture_stage_label[i], ui_font_get(UI_FONT_SIZE_18), 0);
        lv_label_set_text(s_capture_stage_label[i], "");
    }
    set_stage_label(s_capture_stage_label, 0, STR_CAPTURE_STAGE1_PROGRESS, lv_palette_main(LV_PALETTE_GREY));

    start_progress_popup(box);
}

static void cb_capture_now(lv_event_t *e)
{
    (void)e;
    if (!s_has_selected_cam) return;
    /* 2026-09-22(사용자 지적 — 토스트 글리프 깨짐) — what은 로그 문자열에 그대로 섞여 들어감
     * (ui_log_add_err), 로그는 프로젝트 관례상 영문만(project_cntl_stats_tab_log_perf 참고,
     * 폭 트림 로직이 바이트 단위라 멀티바이트 한글이 섞이면 글자가 잘려 깨짐) — 한글 "지금촬영"
     * 대신 영문으로 */
    if (!require_active_or_report(s_selected_cam_mac, "Capture now")) return;

    /* 2026-10-05(사용자 설계) — 잠든 캠(초록)은 진행 팝업 없이 "깨어나면 촬영(최대 약 N초)"만 알림. N = 응답성(잠든 캠이 깨는 주기) */
    if (node_hub_get_conn_state(s_selected_cam_mac) != HUB_CONN_STATE_ACTIVE) {
        photo_rx_capture_now(s_selected_cam_mac);
        uint32_t wake_sec = device_config_get_response_interval_sec();
        char msg[96];
        if (wake_sec) snprintf(msg, sizeof(msg), ui_str(STR_FMT_CAPTURE_ON_WAKE), (unsigned)wake_sec);
        else snprintf(msg, sizeof(msg), "%s", ui_str(STR_CAPTURE_QUEUED_TOAST));  /* 응답성 "즉시"면 주기가 없음 */
        show_toast(msg, lv_palette_main(LV_PALETTE_GREEN));
        ui_log_add("Capture now queued - CAM will shoot on next wake");
        return;
    }
    show_capture_popup();
    photo_rx_capture_now(s_selected_cam_mac);
}

/* 2026-09-19(SD 제거 재설계 — 사진목록 UI 로컬화) — "목록에서 사진 선택 → 가져오기 진행
 * 팝업"/"목록갱신 진행 팝업"은 둘 다 ESP-NOW 왕복이 전제였던 설계라 통째로 제거됨. 사진
 * 선택은 set_selected_photo()가 로컬 SD를 동기로 읽어 바로 화면에 반영하고(cb_photo_row_select
 * 참고), 목록갱신 버튼도 아래처럼 즉시 반환하는 로컬 읽기 한 줄로 충분 — CAM 연결 여부와도
 * 무관해짐(콘 자신의 저장소를 다시 읽는 것뿐) */
static void cb_renew_list(lv_event_t *e)
{
    (void)e;
    if (!s_has_selected_cam) return;
    refresh_photo_list_ui(-1);
}

/* ════════════════════════════════════════════════════════════
 * 모두 지우기 진행 팝업 — 1.접수확인 2.삭제완료대기 3.목록갱신(2026-08-21 3단계 재설계).
 * "CAM/Sens는 지능 없음, Cntl이 상태관리 전담" 원칙 — 예전엔 "접수됐는지"와 "다 지웠는지"를
 * 하나의 고정 타임아웃으로 뭉뚱그려서, 파일이 많으면(수백 개) CAM이 정상 작업 중인데도
 * Cntl이 먼저 포기하는 오탐이 있었음(진짜 ACK는 뒤늦게 도착). 지금촬영의 RECEIVED/SUCCESS
 * 2단계 패턴과 동일하게 분리: CAM이 접수 즉시(삭제 시작 전) 지울 개수를 먼저 알리고
 * (WAIT_RECEIVED), Cntl은 그 개수 기준으로 완료 대기 예산을 계산해서(WAIT_DONE) 진짜 완료
 * ACK만 완료로 인정함 — 타임아웃을 완료로 취급하지 않음. 어느 단계에서 진짜 타임아웃이
 * 나든 통신끊김/CAM중단 둘 중 하나를 가리키는 전용 에러코드를 남김.
 * 접수(WAIT_RECEIVED)조차 안 됐으면 목록 재동기화도 의미 없어 그대로 종료하고, 접수 후
 * 완료(WAIT_DONE)만 실패하면(부분 삭제 가능성) 기존처럼 목록 재조회(SYNC_LIST)로 실제
 * 상태를 다시 확인함 — 그것마저 타임아웃되면 "상태 확인 불가"만 보여주고 기존 목록은
 * 그대로 둠(성공한 것처럼 지우지 않음).
 * ════════════════════════════════════════════════════════════ */
/* 2026-09-19(SD 제거 재설계) — 전체삭제도 로컬 SD 삭제라 ESP-NOW 왕복/단계별 진행팝업이
 * 필요 없어짐(CAM은 이제 지울 SD가 없음). 확인팝업만 그대로 유지, 삭제 자체는 즉시 끝남 */
static void cb_delete_all_confirmed(void *ctx)
{
    (void)ctx;
    if (!s_has_selected_cam) return;
    photo_storage_delete_all(s_selected_cam_mac);
    s_has_selected_photo = false;
    s_photo_page_index = 0;
    refresh_photo_list_ui(-1);
}

static void cb_delete_all(lv_event_t *e)
{
    (void)e;
    if (!s_has_selected_cam) return;
    show_confirm_popup(ui_str(STR_MSG_DELETE_ALL_CONFIRM), MODAL_KIND_WARNING, cb_delete_all_confirmed, NULL);
}

/* CAM 연결이 끊기는 그 순간에 목록/사진개수/SD사용량/미리보기를 전부 비움(2026-08-01,
 * 사용자 지적) — 예전엔 연결 끊기면 화면(camera_content/split_row)만 숨겼을 뿐 내용은
 * 그대로 남아있어서, 재연결하면 목록을 다시 안 가져왔는데도 예전 값이 그대로(꽉 찬 채로)
 * 보이는 문제가 있었음. 연결될 때가 아니라 끊길 때 지워야 함 — 재연결 시엔 사용자가
 * 목록갱신을 누르거나 자동 동기화로 새로 채워짐 */
static void reset_camera_ui_state(void)
{
    s_current_list_count = 0;
    lv_indev_reset(NULL, s_photo_list);
    lv_obj_clean(s_photo_list);
    s_selected_row = NULL;
    s_has_selected_photo = false;  /* 연결이 끊기면(또는 다른 카메라로 전환하면) 선택 모델도
                                       완전히 비움(재연결 후 예전 목록에 있던 (kind,seq)가
                                       새 목록에 우연히 같은 값으로 있어도 잘못 선택된 것처럼
                                       보이지 않게) */
    s_photo_page_index = 0;
    lv_label_set_text(s_list_info_label, "");

    if (s_photo_image) {
        lv_obj_clean(s_photo_box);
        s_photo_image = NULL;
        s_camera_photo_label = lv_label_create(s_photo_box);
        lv_label_set_text(s_camera_photo_label, ui_str(STR_PANEL_NO_PHOTO_YET));
        lv_obj_set_style_text_font(s_camera_photo_label, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_text_color(s_camera_photo_label, lv_palette_main(LV_PALETTE_GREY), 0);
    }
}

/* CAM 선택 적용 — 드롭다운 수동 탭(cb_camera_select_changed)과 refresh_dashboard의 자동 폴백
 * (선택된 CAM이 언페어되거나 처음 페어링될 때) 둘 다 이 함수 하나로 수렴시켜서 동작을
 * 일관되게 함(2026-08-05). mac이 지금 선택과 같으면 아무것도 안 함(불필요한 재요청/화면
 * 깜빡임 방지) — 실제로 바뀔 때만 옛 CAM의 목록/미리보기를 비우고(reset_camera_ui_state,
 * 원래 "연결 끊길 때"만 쓰던 함수를 재사용 — 의미가 정확히 들어맞음: 어느 쪽이든 지금
 * 화면에 있는 목록/사진이 더 이상 유효하지 않다는 뜻) 새 CAM 목록을 자동으로 가져옴 */
static void select_camera(const uint8_t *mac)
{
    if (s_has_selected_cam && memcmp(s_selected_cam_mac, mac, 6) == 0) return;
    memcpy(s_selected_cam_mac, mac, 6);
    s_has_selected_cam = true;
    reset_camera_ui_state();
    refresh_photo_list_ui(-1);  /* 2026-09-19 — 로컬 SD 읽기라 즉시 채워짐, ESP-NOW 요청 불필요 */
}

static void cb_camera_select_changed(lv_event_t *e)
{
    lv_obj_t *dd = (lv_obj_t *)lv_event_get_target(e);
    uint16_t idx = lv_dropdown_get_selected(dd);
    if (idx < (uint16_t)s_cam_dd_count) select_camera(s_cam_dd_macs[idx]);
}

/* 페어링된 CAM 이름 목록이 실제로 바뀌었을 때만 드롭다운 옵션을 다시 그림 — 매초 무조건
 * 다시 그리면 사용자가 마침 드롭다운을 열어보고 있을 때 깜빡이거나 닫혀버림. 옵션 문자열과
 * 동시에 s_cam_dd_macs(인덱스->mac 매핑)도 같이 갱신.
 * 2026-09-22(사용자 지시 — 미연결 상태에서도 과거 촬영 이력 조회 가능해야 함, 라이브+known
 * 혼재 시나리오까지 지원) — macs[0..live_count)는 라이브(nodes[i] 유효), macs[live_count..count)는
 * SD 이력만 있는 known-only(살아있는 노드 정보가 없어 nodes 배열 범위 밖 — MAC 기반 이름으로
 * 폴백) */
static void trim_to_width(char *text, const lv_font_t *font, int32_t max_width);  /* 아래 정의 */

static void rebuild_camera_dropdown_if_changed(const node_hub_node_t *nodes, int live_count,
                                                const uint8_t macs[][6], int count)
{
    /* 2026-10-05(사용자 지적 — 긴 이름(로마자)이 칸을 넘어 스크롤이 생김) — 칸 폭(화살표 자리 뺌)에 맞춰 "..."로 줄임.
     * 줄인 이름을 담을 버퍼는 PSRAM(LVGL 태스크 전용, 1회 할당) */
    static char *s_dd_name = NULL;
    if (!s_dd_name) s_dd_name = heap_caps_malloc(DEVICE_CONFIG_ALIAS_DISP_LEN, MALLOC_CAP_SPIRAM);
    const lv_font_t *dd_font = lv_obj_get_style_text_font(s_camera_select_dd, LV_PART_MAIN);
    int32_t dd_room = lv_obj_get_content_width(s_camera_select_dd) - 24;  /* 24 = 펼침 화살표 자리 */
    if (dd_room < 40) dd_room = 40;
    /* 2026-09-10(사용자 지시 — "카메라 팝업에서 카메라 목록 선택을 alias로 바꿈") — 대시보드
     * 행(3351/3469줄)과 동일한 alias-or-name 패턴. 버퍼는 alias가 name보다 길 수 있어서
     * DEVICE_CONFIG_ALIAS_MAX_LEN 기준으로 잡음(예전엔 ESP_NOW_LINK_NAME_LEN 기준이라 alias
     * 적용 시 넘칠 수 있었음) */
    char options[NODE_HUB_MAX_NODES * (DEVICE_CONFIG_ALIAS_MAX_LEN + 1)];
    size_t off = 0;
    for (int i = 0; i < count; i++) {
        const char *alias = device_config_get_alias_display(macs[i]);  /* 10-05 — 콘 화면은 로마자 */
        char fallback_name[24];
        if (alias[0] == '\0') {
            if (i < live_count) {
                snprintf(fallback_name, sizeof(fallback_name), "%s", nodes[i].name);
            } else {
                snprintf(fallback_name, sizeof(fallback_name), "CAM %02X%02X%02X",
                          macs[i][3], macs[i][4], macs[i][5]);
            }
        }
        const char *display_name = (alias[0] != '\0') ? alias : fallback_name;
        if (s_dd_name) {
            snprintf(s_dd_name, DEVICE_CONFIG_ALIAS_DISP_LEN, "%s", display_name);
            trim_to_width(s_dd_name, dd_font, dd_room);
            display_name = s_dd_name;
        }
        int n = snprintf(options + off, sizeof(options) - off, "%s%s",
                          i > 0 ? "\n" : "", display_name);
        if (n < 0 || (size_t)n >= sizeof(options) - off) break;
        off += (size_t)n;
    }
    options[off] = '\0';

    static char s_prev_options[sizeof(options)] = "";
    if (strcmp(options, s_prev_options) == 0) return;
    strcpy(s_prev_options, options);

    lv_dropdown_set_options(s_camera_select_dd, count > 0 ? options : "");
    s_cam_dd_count = count;
    for (int i = 0; i < count; i++) memcpy(s_cam_dd_macs[i], macs[i], 6);
}

/* 바이트 값을 B/KB/MB/GB 중 알맞은 단위로 자동 스케일링 + 유효숫자 4자리로 표기
 * (2026-08-21, 사용자 지시) — 예: 12345 -> "12.34KB", 56789012 -> "56.78MB" */
static void format_bytes_human(uint32_t bytes, char *buf, size_t buf_size)
{
    static const char *units[] = { "B", "KB", "MB", "GB" };
    double v = (double)bytes;
    int u = 0;
    while (v >= 1024.0 && u < 3) {
        v /= 1024.0;
        u++;
    }
    if (u == 0) {
        snprintf(buf, buf_size, "%u%s", (unsigned)bytes, units[u]);
        return;
    }
    int decimals = (v < 10.0) ? 3 : (v < 100.0) ? 2 : (v < 1000.0) ? 1 : 0;
    snprintf(buf, buf_size, "%.*f%s", decimals, v, units[u]);
}

/* 배터리 표시 공용 포맷 함수(2026-08-22 도입 -> 2026-09-18 재설계, 사용자 지시 — "배터리
 * 표시 스트링을 리턴하는 함수를 공통으로 만들어(센스, 캠, 이후 또 뭐가 붙든)") — 예전엔
 * 캠만 이 함수를 쓰고 센스는 자기 나름대로 인라인으로 "Bat xx%"를 만들어서 서로 포맷이
 * 달랐음(캠="Battery 4.32V (100%)", 센스="Bat 85%") — 센스 쪽 짧은 포맷 하나로 통일하고
 * 캠도 그대로 재사용. mV는 더 이상 표시 안 함(연결됨 행에서 다른 항목과 " / "로 나란히
 * 붙는 자리라 퍼센트만으로 충분, 사용자 확인) */
static void format_battery_tiny(char *buf, size_t buf_size, uint8_t battery_pct)
{
    snprintf(buf, buf_size, "%s %u%%", ui_str(STR_LABEL_BATTERY_TINY), (unsigned)battery_pct);
}

/* 2026-09-27(사용자 지적 — "1시간이 3600s 식으로 나온다") — 캠 목록 행의 촬영주기를 설정 드롭다운과 같은 문구로
 * (STR_OPT_CAPTURE_INTERVAL_LIST의 같은 순번 줄, 한/영 그대로). 프리셋에 없는 값이면 초 단위 */
static void format_capture_interval(char *buf, size_t buf_size, uint32_t sec)
{
    int idx = find_value_index(s_capture_interval_values,
        sizeof(s_capture_interval_values) / sizeof(s_capture_interval_values[0]), sec);
    const char *opt = ui_str(STR_OPT_CAPTURE_INTERVAL_LIST);
    for (int i = 0; idx >= 0 && opt && i < idx; i++) {
        opt = strchr(opt, '\n');
        if (opt) opt++;
    }
    if (idx < 0 || !opt) {
        snprintf(buf, buf_size, "%us", (unsigned)sec);
        return;
    }
    const char *end = strchr(opt, '\n');
    size_t len = end ? (size_t)(end - opt) : strlen(opt);
    if (len >= buf_size) len = buf_size - 1;
    memcpy(buf, opt, len);
    buf[len] = '\0';
}

/* 2026-09-05(사용자 설계) — sensor_channel_type_t(esp_now_link.h) enum -> 콘 로컬 라벨/단위.
 * 와이어엔 enum만 오가고, 사람이 읽을 텍스트는 여기서만 나옴(i18n, ui_strings) — 새 채널
 * 종류가 생기면 여기 case 하나만 추가하면 됨(프로토콜 구조 자체는 안 바뀜) */
/* trim_to_width()는 이 파일 뒤쪽(로그박스 폭 처리부)에 정의됨 — 통계 표/그래프 라벨의
 * "..." 말줄임(2026-09-15 사용자 지시)에도 재사용하려고 앞당겨 선언만 함 */
static void trim_to_width(char *text, const lv_font_t *font, int32_t max_width);

static bool chan_type_to_strs(uint8_t chan_type, ui_str_id_t *label_id, ui_str_id_t *unit_id)
{
    switch (chan_type) {
        case SENSOR_CHAN_TEMP_C:   *label_id = STR_CHAN_LABEL_TEMP_C;   *unit_id = STR_CHAN_UNIT_TEMP_C;   return true;
        case SENSOR_CHAN_HUMI_PCT: *label_id = STR_CHAN_LABEL_HUMI_PCT; *unit_id = STR_CHAN_UNIT_HUMI_PCT; return true;
        case SENSOR_CHAN_CO2_PPM:  *label_id = STR_CHAN_LABEL_CO2_PPM;  *unit_id = STR_CHAN_UNIT_CO2_PPM;  return true;
        case SENSOR_CHAN_NH3_PPM:  *label_id = STR_CHAN_LABEL_NH3_PPM;  *unit_id = STR_CHAN_UNIT_NH3_PPM;  return true;
        default: return false;
    }
}

/* 2026-10-28(사용자 결정 — 데이터에서 뽑는 일반 공식은 측정이 적은 창에서 틀려서 측정량마다 정함) — 그래프 축의 최소 폭과
 * 축 값 소수 자릿수. 창의 실측 폭이 이보다 좁을 때만 이 폭까지 넓힘(stats_graph_series_compute). 0이면 넓히지 않음 */
static void chan_type_axis(uint8_t chan_type, float *min_span, uint8_t *dec)
{
    switch (chan_type) {
        case SENSOR_CHAN_TEMP_C:   *min_span = 3.0f;   *dec = 1; return;
        case SENSOR_CHAN_HUMI_PCT: *min_span = 3.0f;   *dec = 1; return;
        case SENSOR_CHAN_CO2_PPM:  *min_span = 100.0f; *dec = 0; return;
        case SENSOR_CHAN_NH3_PPM:  *min_span = 0.1f;   *dec = 2; return;
        default:                   *min_span = 0.0f;   *dec = 1; return;
    }
}

/* 2026-09-15(사용자 설계 — "각 센서별로 T, H, C, A로 값을 표기") — 센서 판넬 행 전용
 * 한글자 태그(표/그래프의 STR_CHAN_LABEL_*와 별개 — CO2/암모니아는 거기선 아직 "CO2"/
 * "Ammonia"라 여기선 더 짧게 감) */
static char sens_row_chan_letter(uint8_t chan_type)
{
    switch (chan_type) {
        case SENSOR_CHAN_TEMP_C:   return 'T';
        case SENSOR_CHAN_HUMI_PCT: return 'H';
        case SENSOR_CHAN_CO2_PPM:  return 'C';
        case SENSOR_CHAN_NH3_PPM:  return 'A';
        default: return 0;
    }
}

/* 2026-09-15(사용자 지시 — "값도... 두 줄로 나옴. 총 자리수를 4개로 고정하면 좋겠네") —
 * 정수부 자릿수에 따라 소수부를 줄여 전체(정수+소수) 자릿수가 4를 안 넘게. newlib-nano가
 * printf류에서 %f를 지원 안 해서(레포 전역 관례, feedback_lvgl_no_percent_f) 정수
 * 스케일링+수동 분리 유지 */
static void format_value_capped(char *buf, size_t buf_size, float v)
{
    float av = (v < 0) ? -v : v;
    int int_digits = (av < 10.0f) ? 1 : (av < 100.0f) ? 2 : (av < 1000.0f) ? 3 : 4;
    int decimals = 4 - int_digits;
    if (decimals < 0) decimals = 0;
    if (decimals > 2) decimals = 2;

    if (decimals == 0) {
        int whole = (int)(v + (v >= 0 ? 0.5f : -0.5f));
        snprintf(buf, buf_size, "%d", whole);
    } else if (decimals == 1) {
        int scaled = (int)(v * 10.0f + (v >= 0 ? 0.5f : -0.5f));
        snprintf(buf, buf_size, "%d.%d", scaled / 10, abs(scaled % 10));
    } else {
        int scaled = (int)(v * 100.0f + (v >= 0 ? 0.5f : -0.5f));
        snprintf(buf, buf_size, "%d.%02d", scaled / 100, abs(scaled % 100));
    }
}

/* 2026-09-15(사용자 지시 — "주화면에서 현재 4계열 표시를 없애고") — refresh_summary_live_
 * values()는 완전히 제거됨. Summary의 "지금 값" 표시는 Sensor 판넬 행별 T/H/C/A로 대체 */

/* 2026-09-06(사용자 설계) — 통계탭 값 테이블 한 행의 mac -> 노드 이름. 언페어/이름변경 등으로
 * 지금 노드 목록에서 못 찾으면(오래된 기록) mac 뒤 2바이트로 폴백 표시 */
static void find_node_name_by_mac(const uint8_t mac[6], char *out, size_t out_cap)
{
    /* 2026-10-03 — 노드 표는 PSRAM(웹 통계 API가 웹 요청 태스크에서도 부름 — 큰 배열은 스택에 두지 않음) */
    node_hub_node_t *nodes = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    int total = nodes ? node_hub_get_nodes(HUB_NODE_KIND_SENS, nodes, NODE_HUB_MAX_NODES) : 0;
    for (int i = 0; i < total; i++) {
        if (memcmp(nodes[i].mac, mac, 6) == 0) {
            snprintf(out, out_cap, "%s", nodes[i].name);
            heap_caps_free(nodes);
            return;
        }
    }
    heap_caps_free(nodes);
    snprintf(out, out_cap, "%02X%02X", mac[4], mac[5]);
}

/* 2026-09-15(사용자 설계 — 부위/정밀도 대화, "Sensor kind는... 접속한 장치의 센서 정보를
 * 보고 부위, 정밀도를 판단할 수 있게 하드코딩해야 할 듯") — sensor_kind_t(+chan_type) ->
 * {뷰 그룹, 정밀여부} 고정 매핑. 새 저장 포맷 불필요 — node_hub_node_t.sensor_kind를
 * find_node_name_by_mac()과 동일한 방식으로 조회해서 판단(project_cntl_stats_grouping_2026_09_15
 * 참고). SHT40/DHT22는 앞으로도 안 씀(사용자 확인)이라 표에 없음 — 없는 (kind,chan_type)은
 * "미분류"로 처리. */
typedef enum {
    STATS_VIEW_GROUP_AIR  = 0,  /* 온습도(공기) — SCD41/SHT45 */
    STATS_VIEW_GROUP_AGAR = 1,  /* Agar(접촉 온도) — PT100, DS18B20 */
    STATS_VIEW_GROUP_GAS  = 2,  /* 이산화탄소/암모니아 */
} stats_view_group_t;

typedef struct {
    uint8_t             kind;       /* sensor_kind_t */
    uint8_t             chan_type;  /* sensor_channel_type_t — 같은 kind도 채널별로 그룹이
                                        다를 수 있음(SCD41의 CO2=가스, 온습도=공기) */
    stats_view_group_t  group;
    bool                is_precise; /* AIR 그룹 안에서만 의미: true=정밀(Precise), false=간이(Basic) */
} stats_kind_channel_info_t;

static const stats_kind_channel_info_t s_stats_kind_channel_table[] = {
    { SENSOR_KIND_SCD41, SENSOR_CHAN_TEMP_C,   STATS_VIEW_GROUP_AIR, false },
    { SENSOR_KIND_SCD41, SENSOR_CHAN_HUMI_PCT, STATS_VIEW_GROUP_AIR, false },
    { SENSOR_KIND_SCD41, SENSOR_CHAN_CO2_PPM,  STATS_VIEW_GROUP_GAS, false },
    { SENSOR_KIND_SHT45, SENSOR_CHAN_TEMP_C,   STATS_VIEW_GROUP_AIR, true  },
    { SENSOR_KIND_SHT45, SENSOR_CHAN_HUMI_PCT, STATS_VIEW_GROUP_AIR, true  },
    { SENSOR_KIND_MQ137, SENSOR_CHAN_NH3_PPM,  STATS_VIEW_GROUP_GAS, false },
    { SENSOR_KIND_SC05,  SENSOR_CHAN_NH3_PPM,  STATS_VIEW_GROUP_GAS, false },
    { SENSOR_KIND_PT100, SENSOR_CHAN_TEMP_C,   STATS_VIEW_GROUP_AGAR, false },  /* 2026-09-30 */
    { SENSOR_KIND_DS18B20, SENSOR_CHAN_TEMP_C, STATS_VIEW_GROUP_AGAR, false },  /* 2026-09-30 */
};

static uint8_t find_node_kind_by_mac(const uint8_t mac[6])
{
    node_hub_node_t nodes[NODE_HUB_MAX_NODES];
    int total = node_hub_get_nodes(HUB_NODE_KIND_SENS, nodes, NODE_HUB_MAX_NODES);
    for (int i = 0; i < total; i++) {
        if (memcmp(nodes[i].mac, mac, 6) == 0) return nodes[i].sensor_kind;
    }
    /* 2026-09-19(통계 분류 영구저장) — 이번 부팅에서 아직 재접속 안 한(=살아있는 목록에
     * 없는) 센스는 영구저장된 값으로 폴백 — 없으면 sens_kind_store_get() 자체가 UNKNOWN(0)
     * 반환 */
    return sens_kind_store_get(mac);
}

/* mac+chan_type -> {그룹, 정밀여부}. 미분류(매핑에 없는 kind, 또는 아예 모르는 mac)면 false.
 * 테스트 오버라이드 없음 — 항상 실제 분류표 그대로(Air는 항상 실측대로 표시됨).
 * 라이브 노드(node_hub_get_nodes())에서 직접 얻은 mac을 분류할 때만 씀(예: SR/Power
 * Control 소스 장치 선택 — 그 드랍다운은 라이브 노드만 나열하므로 여기선 mac 역조회가
 * 안전함). 그래프/개괄판넬 쪽은 아래 stats_classify_by_kind()로 대체됨(2026-09-19) */
static bool stats_classify(const uint8_t mac[6], uint8_t chan_type,
                            stats_view_group_t *out_group, bool *out_is_precise)
{
    uint8_t kind = find_node_kind_by_mac(mac);
    for (size_t i = 0; i < sizeof(s_stats_kind_channel_table) / sizeof(s_stats_kind_channel_table[0]); i++) {
        if (s_stats_kind_channel_table[i].kind == kind && s_stats_kind_channel_table[i].chan_type == chan_type) {
            if (out_group) *out_group = s_stats_kind_channel_table[i].group;
            if (out_is_precise) *out_is_precise = s_stats_kind_channel_table[i].is_precise;
            return true;
        }
    }
    return false;
}

/* 2026-09-19(계열 자기서술 재설계, 사용자 설계 — "레코드의 값이 어떤 계열인지만 알면
 * 항상 대처 가능한 그림을 그릴 수 있다") — kind를 mac으로 역조회하지 않고, 이미 알고
 * 있는 kind를 바로 분류표에 대입. stats_classify()와 표는 같지만 조회 방향이 다름 */
static bool stats_classify_by_kind(uint8_t kind, uint8_t chan_type,
                                    stats_view_group_t *out_group, bool *out_is_precise)
{
    for (size_t i = 0; i < sizeof(s_stats_kind_channel_table) / sizeof(s_stats_kind_channel_table[0]); i++) {
        if (s_stats_kind_channel_table[i].kind == kind && s_stats_kind_channel_table[i].chan_type == chan_type) {
            if (out_group) *out_group = s_stats_kind_channel_table[i].group;
            if (out_is_precise) *out_is_precise = s_stats_kind_channel_table[i].is_precise;
            return true;
        }
    }
    return false;
}

/* ════════════════════════════════════════════════════════════
 * 2026-09-28(사용자 설계 — 그래프는 저장된 테이블을 계열별로, 스케일에 맞게 보여줄 뿐) — 창(window) 모델.
 * 예전엔 계열(mac)을 1주 스케일 집계 파일 전체에서 따로 찾고(stats_agg_collect_macs — 1주 칸이 2.8시간마다 닫혀서
 * 그 전엔 계열 0개, SD 손상으로 그 파일이 없어지면 영영 0개), 값은 mac마다 따로 읽었음. 이제 그 스케일의 창 안에
 * 저장된 칸을 한 번 읽고, 그 안에 있는 (mac, kind, chan_type)이 곧 계열. 그래프/Overview/SR 판정이 같은 모델을 씀
 * ════════════════════════════════════════════════════════════ */
#define STATS_WIN_MAX_SERIES  24
#define STATS_WIN_MAX_BUCKETS (STATS_AGG_POINTS_PER_SCALE * STATS_WIN_MAX_SERIES)

/* 개괄·웹의 Agar(배지 온도) 줄 수 — 배지 자리 수와 같음 */
#define STATS_AGAR_MAX_SLOTS 4   /* 2026-11-14 — 배지 자리 4(SREG_MAX_SLOTS) */
#define STATS_GAS_MAX_SLOTS  2

/* 2026-10-23(사용자 설계 — 센서 중심 구조 3단계) — 계열 = 센싱(sensor_registry). 칸 자신이 무엇을(chan_type)·어디·정밀도(attr)를
 * 들고 있음. 예전(09-28~10-22)엔 (보드 MAC, kind, chan_type) — 한 보드의 같은 값 종류가 섞였음 */
typedef struct {
    uint16_t sensing;
    uint8_t  chan_type;
    uint8_t  attr;       /* STATS_ATTR_* */
    uint32_t first_t;    /* 창 안에서 이 계열의 첫/마지막 칸 시작시각 */
    uint32_t last_t;
} stats_win_series_t;

typedef struct {
    stats_bucket_t     *b;         /* PSRAM, STATS_WIN_MAX_BUCKETS */
    uint32_t            nb;
    stats_win_series_t  s[STATS_WIN_MAX_SERIES];
    int                 ns;
    uint8_t            *b_series;  /* PSRAM — 칸마다 s[] 인덱스(0xFF=계열 표가 넘쳐 버림) */
    uint32_t            start;
    uint32_t            bucket_width;
} stats_window_t;

/* 창 하나당 한 번만 할당(PSRAM, 스택엔 안 둠) — 호출하는 곳(그래프/Overview/SR 판정 태스크)마다 따로 가짐 */
static stats_window_t *stats_window_alloc(void)
{
    stats_window_t *w = heap_caps_calloc(1, sizeof(*w), MALLOC_CAP_SPIRAM);
    if (!w) return NULL;
    w->b = heap_caps_malloc(sizeof(stats_bucket_t) * STATS_WIN_MAX_BUCKETS, MALLOC_CAP_SPIRAM);
    w->b_series = heap_caps_malloc(STATS_WIN_MAX_BUCKETS, MALLOC_CAP_SPIRAM);
    if (!w->b || !w->b_series) {
        heap_caps_free(w->b);
        heap_caps_free(w->b_series);
        heap_caps_free(w);
        return NULL;
    }
    return w;
}

/* [start,end) 창의 저장된 칸을 읽어 계열 표를 만듦. false = SD 자체 오류(회로차단기) */
static bool stats_window_load(stats_window_t *w, uint8_t scale_idx, uint32_t start, uint32_t end)
{
    w->nb = 0;
    w->ns = 0;
    w->start = start;
    w->bucket_width = STATS_SCALE_SECONDS[scale_idx] / STATS_AGG_POINTS_PER_SCALE;
    if (w->bucket_width == 0) w->bucket_width = 1;
    w->nb = stats_agg_read_window(scale_idx, start, end, w->b, STATS_WIN_MAX_BUCKETS);
    if (w->nb == 0 && stats_store_had_io_error()) return false;
    for (uint32_t i = 0; i < w->nb; i++) {
        const stats_bucket_t *bk = &w->b[i];
        if (bk->sensing == 0) { w->b_series[i] = 0xFF; continue; }   /* 2026-10-28 — 지운 기록(완전히 지우기) */
        int k = 0;
        while (k < w->ns && w->s[k].sensing != bk->sensing) k++;
        if (k == w->ns) {
            if (w->ns >= STATS_WIN_MAX_SERIES) { w->b_series[i] = 0xFF; continue; }
            w->s[k].sensing = bk->sensing;
            w->s[k].chan_type = bk->chan_type;
            w->s[k].attr = bk->attr;
            w->s[k].first_t = bk->bucket_start_unix;
            w->ns++;
        }
        w->s[k].last_t = bk->bucket_start_unix;
        w->b_series[i] = (uint8_t)k;
    }
    return true;
}

/* 2026-10-23 — (무엇을, 어디·정밀도)가 이 보기(그룹, 공기면 정밀/간이까지)에 속하는지 */
static bool stats_attr_in_view(uint8_t chan_type, uint8_t attr, stats_view_group_t group, bool want_precise)
{
    bool sub = (attr & STATS_ATTR_SUBSTRATE) != 0;
    bool prec = (attr & STATS_ATTR_PRECISE) != 0;
    switch (group) {
        case STATS_VIEW_GROUP_AIR:  return !sub && (chan_type == SENSOR_CHAN_TEMP_C || chan_type == SENSOR_CHAN_HUMI_PCT) && prec == want_precise;
        case STATS_VIEW_GROUP_AGAR: return sub && chan_type == SENSOR_CHAN_TEMP_C;
        default:                    return chan_type == SENSOR_CHAN_CO2_PPM || chan_type == SENSOR_CHAN_NH3_PPM;
    }
}

static uint8_t stats_sensing_attr(const sreg_sensing_t *g)
{
    return (g->precise ? STATS_ATTR_PRECISE : 0) | (g->where == SENSING_WHERE_SUBSTRATE ? STATS_ATTR_SUBSTRATE : 0);
}

/* 2026-10-23(사용자 결정 — 정밀이 있으면 간이는 쓰지 않음) — 공기 chan_type의 정밀 센싱이 시스템에 있는지 */
static bool stats_precise_exists(uint8_t chan_type)
{
    /* 2026-11-12 — 목록은 PSRAM(예전엔 스택에 sreg_sensing_t 16개 — 큰 데이터 스택 금지 규칙) */
    sreg_sensing_t *list = heap_caps_malloc(sizeof(sreg_sensing_t) * SREG_MAX_SENSINGS, MALLOC_CAP_SPIRAM);
    if (!list) return false;
    int n = sreg_list_sensings(list, SREG_MAX_SENSINGS);
    bool found = false;
    for (int i = 0; i < n && !found; i++) {
        found = list[i].what == chan_type && list[i].where == SENSING_WHERE_AIR && list[i].precise;
    }
    heap_caps_free(list);
    return found;
}

/* 슬롯 = 센싱 하나(2026-10-23 — 센서를 바꿔도 센싱이 이어지므로 예전의 기기 사슬 "C->F"는 필요 없음). 구조체는 그대로 두고 n은 0 또는 1 */
#define STATS_CHAIN_MAX 4
typedef struct {
    uint16_t sensing[STATS_CHAIN_MAX];
    int      series[STATS_CHAIN_MAX];  /* 창 안의 계열 인덱스, -1 = 창엔 기록 없는 붙어 있는 센싱(이름만) */
    int      n;
    uint32_t last_t;
} stats_chain_t;

/* 이 보기에 속하는 센싱을 슬롯으로 — 센싱 목록 순서(같은 종류는 번호순) + 목록에 없는 창 안 계열. 기기(센서)가 없고 창에도 기록이
 * 없는 센싱은 그리지 않음(사용자 결정 10-23). 반환: 슬롯 수(<= max_slots) */
static int stats_build_chains(const stats_window_t *w, stats_view_group_t group, uint8_t chan_type, bool want_precise,
                              stats_chain_t *out, int max_slots)
{
    int slots = 0;
    sreg_sensing_t *list = heap_caps_malloc(sizeof(sreg_sensing_t) * SREG_MAX_SENSINGS, MALLOC_CAP_SPIRAM);
    int nl = list ? sreg_list_sensings(list, SREG_MAX_SENSINGS) : 0;
    for (int a = 1; a < nl; a++) {   /* 번호순 */
        sreg_sensing_t t = list[a];
        int b = a - 1;
        while (b >= 0 && (list[b].ordinal > t.ordinal || (list[b].ordinal == t.ordinal && list[b].id > t.id))) { list[b + 1] = list[b]; b--; }
        list[b + 1] = t;
    }
    for (int i = 0; i < nl && slots < max_slots; i++) {
        const sreg_sensing_t *g = &list[i];
        if (g->what != chan_type || !stats_attr_in_view(g->what, stats_sensing_attr(g), group, want_precise)) continue;
        int k = -1;
        for (int q = 0; q < w->ns; q++) if (w->s[q].sensing == g->id) { k = q; break; }
        uint8_t mac[6];
        if (k < 0 && !sreg_sensing_board(g->id, mac)) continue;
        out[slots].n = 1;
        out[slots].sensing[0] = g->id;
        out[slots].series[0] = k;
        out[slots].last_t = (k >= 0) ? w->s[k].last_t : 0;
        slots++;
    }
    heap_caps_free(list);
    for (int q = 0; q < w->ns && slots < max_slots; q++) {   /* 목록에 없는 센싱의 옛 기록 */
        if (w->s[q].chan_type != chan_type || !stats_attr_in_view(w->s[q].chan_type, w->s[q].attr, group, want_precise)) continue;
        bool have = false;
        for (int c = 0; c < slots; c++) if (out[c].sensing[0] == w->s[q].sensing) have = true;
        if (have) continue;
        out[slots].n = 1;
        out[slots].sensing[0] = w->s[q].sensing;
        out[slots].series[0] = q;
        out[slots].last_t = w->s[q].last_t;
        slots++;
    }
    return slots;
}


static bool stats_chain_has_series(const stats_chain_t *ch, int series_idx)
{
    for (int m = 0; m < ch->n; m++) {
        if (ch->series[m] == series_idx) return true;
    }
    return false;
}

/* 2026-10-23 — 센싱 이름(콘 화면): 배지 = "Agar N T", 공기 = "Air T(정밀)", 가스 = 값 이름. 사람이 보는 단위는 센싱 값(사용자) */
static void stats_sensing_label(uint16_t sensing, uint8_t chan_type, uint8_t attr, char *out, size_t cap)
{
    ui_str_id_t lbl, unit;
    if (attr & STATS_ATTR_SUBSTRATE) {
        sreg_sensing_t g;
        int ord = sreg_get_sensing(sensing, &g) ? g.ordinal : 0;
        char a[24];
        snprintf(a, sizeof(a), ui_str(STR_AGAR_SLOT_FMT), ord ? ord : 1);
        snprintf(out, cap, "%s %s", a, ui_str(STR_CHAN_LABEL_TEMP_C));
    } else if (chan_type == SENSOR_CHAN_TEMP_C || chan_type == SENSOR_CHAN_HUMI_PCT) {
        snprintf(out, cap, "%s(%s)", ui_str(chan_type == SENSOR_CHAN_TEMP_C ? STR_OVERVIEW_AIR_TEMP : STR_OVERVIEW_AIR_HUMI),
                 ui_str((attr & STATS_ATTR_PRECISE) ? STR_PRECISION_PRECISE : STR_PRECISION_BASIC));
    } else if (chan_type_to_strs(chan_type, &lbl, &unit)) {
        snprintf(out, cap, "%s", ui_str(lbl));
    } else {
        snprintf(out, cap, "#%u", (unsigned)sensing);
    }
}

/* 슬롯(센싱)의 이름 */
static void stats_chain_label(const stats_chain_t *ch, char *out, size_t out_cap)
{
    out[0] = '\0';
    if (ch->n == 0) return;
    sreg_sensing_t g;
    if (sreg_get_sensing(ch->sensing[0], &g)) stats_sensing_label(g.id, g.what, stats_sensing_attr(&g), out, out_cap);
    else snprintf(out, out_cap, "#%u", (unsigned)ch->sensing[0]);
}


/* 웹용 — 슬롯 센싱의 구분값(웹이 언어에 맞춰 이름을 만듦) */
static void stats_chain_attrs(const stats_chain_t *ch, uint8_t *attr, uint8_t *ord)
{
    *attr = 0;
    *ord = 0;
    sreg_sensing_t g;
    if (ch->n > 0 && sreg_get_sensing(ch->sensing[0], &g)) { *attr = stats_sensing_attr(&g); *ord = g.ordinal; }
}

/* 2026-11-14 — 배지 온도 센싱이 그 보드 안에서 몇 번째인지(번호순, 1부터) */
static int stats_substrate_index_on_board(const sreg_sensing_t *g, const uint8_t mac[6])
{
    sreg_sensing_t *list = heap_caps_malloc(sizeof(sreg_sensing_t) * SREG_MAX_SENSINGS, MALLOC_CAP_SPIRAM);
    if (!list) return g->ordinal ? g->ordinal : 1;
    int n = sreg_list_sensings(list, SREG_MAX_SENSINGS), idx = 1;
    for (int i = 0; i < n; i++) {
        const sreg_sensing_t *o = &list[i];
        if (o->id == g->id || o->what != g->what || o->where != g->where || o->ordinal >= g->ordinal) continue;
        uint8_t m[6];
        if (sreg_sensing_board(o->id, m) && memcmp(m, mac, 6) == 0) idx++;
    }
    heap_caps_free(list);
    return idx;
}


/* 사슬 하나의 창 안 min/max/avg(칸 값 전체). 데이터 없으면 false */
static bool stats_chain_stat(const stats_window_t *w, const stats_chain_t *ch, float *out_min, float *out_max, float *out_avg)
{
    bool have = false;
    float mn = 0.0f, mx = 0.0f;
    double sum = 0.0;
    uint32_t cnt = 0;
    for (uint32_t i = 0; i < w->nb; i++) {
        if (w->b_series[i] == 0xFF || !stats_chain_has_series(ch, w->b_series[i])) continue;
        float v = w->b[i].avg_value;
        if (!have) { mn = mx = v; have = true; }
        else { if (v < mn) mn = v; if (v > mx) mx = v; }
        sum += (double)v;
        cnt++;
    }
    if (!have) return false;
    *out_min = mn;
    *out_max = mx;
    *out_avg = (float)(sum / (double)cnt);
    return true;
}

/* 2026-09-15(사용자 설계 — "1번기기 최대100 최소10 평균30, 2번기기 최대90 최소5 평균50 ->
 * 그룹 100/5/40") — 최대=기기별 최대의 최대, 최소=기기별 최소의 최소, 평균=기기별 평균의
 * 평균(표본수 가중 아님). 2026-09-28부터 "기기" 단위가 사슬(슬롯) */
static bool stats_blend_chains(const stats_window_t *w, const stats_chain_t *chains, int n,
                               float *out_min, float *out_max, float *out_avg)
{
    bool have = false;
    float mn = 0.0f, mx = 0.0f;
    double avg_sum = 0.0;
    int avg_count = 0;
    for (int c = 0; c < n; c++) {
        float dmn, dmx, davg;
        if (!stats_chain_stat(w, &chains[c], &dmn, &dmx, &davg)) continue;
        if (!have) { mn = dmn; mx = dmx; have = true; }
        else { if (dmn < mn) mn = dmn; if (dmx > mx) mx = dmx; }
        avg_sum += (double)davg;
        avg_count++;
    }
    if (!have) return false;
    *out_min = mn;
    *out_max = mx;
    *out_avg = (float)(avg_sum / (double)avg_count);
    return true;
}
/* 2026-11-12 — 예전 ui_main_query_power_source_value(릴레이 기준값 = 최근 5분 통계 창)는 없앰. 기준값은 power_relay.c의 기준 측정기 상태가 냄 */

/* 개괄 판넬(2026-09-07 재설계, 구 "최대/최소 판넬") — 좌=온도/이산화탄소,
 * 우=습도/암모니아. Scale 드롭다운으로 고른 기간 기준으로 재계산(사용자 확정:
 * "스케일마다 계산해야되"). Max/Min/Average 범례는 제목(STR_PANEL_STATS_OVERVIEW)에
 * 한 번만 있고, 각 줄은 "라벨[단위]: 값 / 값 / 값"만(사용자 재지시 — 이산화탄소처럼
 * 긴 값이 X/N/A 반복으로 줄바꿈되던 문제 해결) */
/* 2026-09-10에 있던 개괄->그래프 min/max 캐시 공유 최적화는 2026-09-15 그룹/mac 기반
 * 재설계로 제거됨(refresh_stats_overview_panel() 헤더 주석 참고 — 인덱스 0..3 캐시로는
 * 더 이상 표현 불가능한 임의 mac/그룹 조합이 됨) */

/* 2026-09-10(재설계 — [[project_cntl_sd_reliability_redesign_2026_09_10]]) — 태스크 격리
 * 아키텍처(별도 워커+뮤텍스+세마포어)는 잘못된 진단(SD 에러를 "행"으로 오판) 위에 지어졌던
 * 구조라 전부 제거함. 실제 SD 에러는 fail(정상 리턴, 유한시간)이었고, 진짜 문제는 그 fail을
 * 무시하고 계속 다음 것도 시도해서 누적된 것 — 고쳐야 할 건 회로차단기(첫 fail에서 그 틱
 * 전체 중단)이지 격리가 아니었음. 그래서 원래대로 LVGL 태스크(2초 타이머)에서 직접 SD를
 * 부르되, 각 단계는 bool을 리턴해서 "SD 자체 문제로 실패했는지"(stats_store_had_io_error(),
 * "데이터 없음"과 구분됨)를 알리고, 그러면 그 틱의 나머지 단계를 전부 건너뜀(사용자 지시:
 * "SD 조회 fail이면, 다른 값도 믿을 수 없어. 즉시 중단이지") */

/* chan_type별 min/max/avg를 개요판넬 라벨에 반영. 리턴값 false = SD 자체 오류(그 틱 중단) */
/* 2026-09-15(사용자 지적 — "드랍다운이 열리는 속도 자체가 늦어... 사전 집계만 열면 되도록")
 * — 예전엔 stats_store_get_min_max_avg_since()로 그 창 범위의 원본 로그를 전부 순차
 * 스캔했음(파일 헤더 주석: "1주 창 기준 추정 26초+"를 피하려고 사전집계를 만들었는데 정작
 * 이 개괄판넬은 안 옮겨져 있었음). 게다가 cb_stats_scale_changed()가 이걸 동기 호출이라
 * 드랍다운 값변경 직후(그래프 async 갱신보다도 먼저) UI 스레드를 그대로 막고 있었음 — 그래프
 * 자신이 이미 쓰는 사전집계 버킷(stats_agg_read_window)으로 바꿔서 원본 스캔을 없앰. 최대
 * 60개 버킷만 보므로 min/max/avg가 원본 전수 스캔 대비 근사치지만, 그래프에 실제로 표시되는
 * 값과 동일한 소스라 오히려 일관성 있음 */
/* 라벨 포맷 공용 헬퍼 — "라벨접미사[단위]: max/min/avg" 또는 "라벨접미사: 데이터 없음" */
static void stats_format_overview_line(char *out, size_t out_cap, const char *label,
                                        ui_str_id_t unit_id, bool have_range,
                                        float mn, float mx, float avg)
{
    if (have_range) {
        int mx_s = (int)(mx * 100.0f + 0.5f);
        int mn_s = (int)(mn * 100.0f + 0.5f);
        int avg_s = (int)(avg * 100.0f + 0.5f);
        snprintf(out, out_cap, ui_str(STR_STATS_OVERVIEW_ROW_FMT), label, ui_str(unit_id),
                 mx_s / 100, mx_s % 100, mn_s / 100, mn_s % 100, avg_s / 100, avg_s % 100);
    } else {
        snprintf(out, out_cap, "%s: %s", label, ui_str(STR_STATS_OVERVIEW_NO_DATA));
    }
}

/* 2026-09-15(사용자 지시 — "Air T, Air H, Agar T는 역상으로... 콜론까지만") — 탭 가능한
 * 줄 전용: "라벨[단위]:" 부분(badge, 역상 스타일)과 "max/min/avg" 부분(value, 보통 스타일)을
 * 따로 채움 — 데이터 없으면 value에 "데이터 없음"만 들어가고 badge는 그대로 */
static void stats_format_overview_badge_value(char *badge_out, size_t badge_cap,
                                               char *value_out, size_t value_cap,
                                               const char *label, ui_str_id_t unit_id,
                                               bool have_range, float mn, float mx, float avg)
{
    snprintf(badge_out, badge_cap, "%s[%s]:", label, ui_str(unit_id));
    if (have_range) {
        int mx_s = (int)(mx * 100.0f + 0.5f);
        int mn_s = (int)(mn * 100.0f + 0.5f);
        int avg_s = (int)(avg * 100.0f + 0.5f);
        snprintf(value_out, value_cap, "%d.%02d / %d.%02d / %d.%02d",
                 mx_s / 100, mx_s % 100, mn_s / 100, mn_s % 100, avg_s / 100, avg_s % 100);
    } else {
        snprintf(value_out, value_cap, "%s", ui_str(STR_STATS_OVERVIEW_NO_DATA));
    }
}

/* 2026-09-15(사용자 설계 — 부위/정밀도 대화 전체) — 개괄 판넬 재설계:
 *   - Air Temperature/Humidity: 탭으로 정밀(SHT45)<->간이(SCD41) 토글, 한 종류에 기기가
 *     여러 대면 stats_blend_chains()로 블렌딩.
 *   - Agar Temperature: 탭으로 혼합->Agar1->Agar2->...->혼합 순환.
 *   - CO2/암모니아: 가스군 전체를 블렌딩(장치별 개별 표시는 그래프 쪽 담당, 오늘 설계
 *     범위는 Overview는 Air/Agar만 명시됐음).
 * 2026-09-11에 있던 개괄->그래프 min/max 캐시 재사용 최적화는 여기서 뺌 — 그래프가 이제
 * 고정 4계열이 아니라 그룹/토글/순환 상태에 따라 달라지는 임의 mac을 읽으므로, 캐시 키가
 * 인덱스 0..3으로는 더 이상 표현이 안 됨. SD 읽기 자체는 실측 ~86ms 수준(오늘 세션 타이밍
 * 계측 기준)이라 중복 읽기 비용은 감수 가능 판단 */
/* 2026-11-14(사용자 설계 — 개요) — 창 통계를 한 번에. 콘 개요와 웹이 같이 씀. 리턴 false = SD 자체 오류 */
static bool stats_overview_compute(const stats_window_t *w, stats_chain_t *chains, ui_stats_overview_t *out)
{
    int n;
    ui_stats_mma_t *m;
    for (int p = 0; p < 2; p++) {   /* [0] 간이 1대, [1] 정밀 전부(최대 STATS_AGAR_MAX_SLOTS) */
        int cap = p ? STATS_AGAR_MAX_SLOTS : 1;
        n = stats_build_chains(w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_TEMP_C, p == 1, chains, cap);
        m = &out->air_t[p];
        m->have = (n > 0) && stats_blend_chains(w, chains, n, &m->mn, &m->mx, &m->avg);
        n = stats_build_chains(w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_HUMI_PCT, p == 1, chains, cap);
        m = &out->air_h[p];
        m->have = (n > 0) && stats_blend_chains(w, chains, n, &m->mn, &m->mx, &m->avg);
    }
    n = stats_build_chains(w, STATS_VIEW_GROUP_AGAR, SENSOR_CHAN_TEMP_C, false, chains, STATS_AGAR_MAX_SLOTS);
    m = &out->agar;
    m->have = (n > 0) && stats_blend_chains(w, chains, n, &m->mn, &m->mx, &m->avg);
    n = stats_build_chains(w, STATS_VIEW_GROUP_GAS, SENSOR_CHAN_CO2_PPM, false, chains, 1);
    m = &out->co2;
    m->have = (n > 0) && stats_blend_chains(w, chains, n, &m->mn, &m->mx, &m->avg);
    n = stats_build_chains(w, STATS_VIEW_GROUP_GAS, SENSOR_CHAN_NH3_PPM, false, chains, 1);
    m = &out->nh3;
    m->have = (n > 0) && stats_blend_chains(w, chains, n, &m->mn, &m->mx, &m->avg);
    /* 그 종류 기기가 붙어 있는지(센싱의 센서가 보드에 붙어 있음) */
    out->has_air = out->has_agar = out->has_co2 = out->has_nh3 = false;
    sreg_sensing_t *list = heap_caps_malloc(sizeof(sreg_sensing_t) * SREG_MAX_SENSINGS, MALLOC_CAP_SPIRAM);
    int nl = list ? sreg_list_sensings(list, SREG_MAX_SENSINGS) : 0;
    for (int i = 0; i < nl; i++) {
        uint8_t mac[6];
        if (!sreg_sensing_board(list[i].id, mac)) continue;
        if (list[i].what == SENSOR_CHAN_CO2_PPM) out->has_co2 = true;
        else if (list[i].what == SENSOR_CHAN_NH3_PPM) out->has_nh3 = true;
        else if (list[i].what == SENSOR_CHAN_TEMP_C || list[i].what == SENSOR_CHAN_HUMI_PCT) {
            if (list[i].where == SENSING_WHERE_SUBSTRATE) out->has_agar = true;
            else out->has_air = true;
        }
    }
    heap_caps_free(list);
    return !stats_store_had_io_error();
}

static void stats_overview_show(lv_obj_t *row, bool show)
{
    if (!row) return;
    if (show) lv_obj_remove_flag(row, LV_OBJ_FLAG_HIDDEN);
    else      lv_obj_add_flag(row, LV_OBJ_FLAG_HIDDEN);
}

/* 2026-11-14(사용자 설계 — 개요) — 순서 Air T, Air H, Agar T, 그다음 CO2·암모니아. Air T·H = 정밀 평균(정밀 센싱 전부), 창에 정밀
 * 기록이 없으면 간이(라벨에 "(간이)"), 탭하면 정밀 <-> 간이. Agar T = 배지 평균만(탭 없음). 기기가 있는데 기록이 없으면 "값 없음",
 * 기기가 없으면 줄을 숨김. 값은 창 통계(최대/최소/평균) */
static bool refresh_stats_overview_panel(void)
{
    uint16_t idx = lv_dropdown_get_selected(s_stats_scale_dd);
    if (idx >= STATS_SCALE_COUNT) idx = 0;
    uint32_t scale_sec = STATS_SCALE_SECONDS[idx];
    uint32_t now = rtc_sync_get_unix_time();
    uint32_t window_start = (now > scale_sec) ? now - scale_sec : 0;

    static stats_window_t *s_ov_win = NULL;
    static stats_chain_t *s_ov_chains = NULL;
    static ui_stats_overview_t *s_ov = NULL;
    if (!s_ov_win) s_ov_win = stats_window_alloc();
    if (!s_ov_chains) s_ov_chains = heap_caps_calloc(STATS_AGAR_MAX_SLOTS, sizeof(stats_chain_t), MALLOC_CAP_SPIRAM);
    if (!s_ov) s_ov = heap_caps_calloc(1, sizeof(*s_ov), MALLOC_CAP_SPIRAM);
    if (!s_ov_win || !s_ov_chains || !s_ov) return true;
    if (!stats_window_load(s_ov_win, (uint8_t)idx, window_start, now)) return false;
    bool ok = stats_overview_compute(s_ov_win, s_ov_chains, s_ov);
    const ui_stats_overview_t *o = s_ov;

    char badge[64], value[96], label[64], line[128];
    /* 공기 — 정밀을 원하고 창에 정밀 기록이 있으면 정밀, 아니면 간이 */
    bool t_fine = s_overview_air_temp_precise && o->air_t[1].have;
    const ui_stats_mma_t *m = &o->air_t[t_fine ? 1 : 0];
    snprintf(label, sizeof(label), "%s(%s)", ui_str(STR_OVERVIEW_AIR_TEMP), ui_str(t_fine ? STR_PRECISION_PRECISE : STR_PRECISION_BASIC));
    stats_format_overview_badge_value(badge, sizeof(badge), value, sizeof(value), label, STR_CHAN_UNIT_TEMP_C, m->have, m->mn, m->mx, m->avg);
    lv_label_set_text(s_overview_temp_badge, badge);
    lv_label_set_text(s_overview_temp_value, value);

    bool h_fine = s_overview_air_humi_precise && o->air_h[1].have;
    m = &o->air_h[h_fine ? 1 : 0];
    snprintf(label, sizeof(label), "%s(%s)", ui_str(STR_OVERVIEW_AIR_HUMI), ui_str(h_fine ? STR_PRECISION_PRECISE : STR_PRECISION_BASIC));
    stats_format_overview_badge_value(badge, sizeof(badge), value, sizeof(value), label, STR_CHAN_UNIT_HUMI_PCT, m->have, m->mn, m->mx, m->avg);
    lv_label_set_text(s_overview_humi_badge, badge);
    lv_label_set_text(s_overview_humi_value, value);
    stats_overview_show(lv_obj_get_parent(s_overview_temp_badge), o->has_air);
    stats_overview_show(lv_obj_get_parent(s_overview_humi_badge), o->has_air);

    m = &o->agar;
    stats_format_overview_line(line, sizeof(line), ui_str(STR_OVERVIEW_AGAR_TEMP), STR_CHAN_UNIT_TEMP_C, m->have, m->mn, m->mx, m->avg);
    lv_label_set_text(s_overview_agar_value, line);
    stats_overview_show(s_overview_agar_value, o->has_agar);
    stats_overview_show(s_overview_agar_pad, o->has_agar);   /* 오른쪽 빈칸 — 줄 높이를 맞춤 */

    m = &o->co2;
    stats_format_overview_line(line, sizeof(line), ui_str(STR_CHAN_LABEL_CO2_PPM), STR_CHAN_UNIT_CO2_PPM, m->have, m->mn, m->mx, m->avg);
    lv_label_set_text(s_overview_co2_label, line);
    stats_overview_show(s_overview_co2_label, o->has_co2);
    m = &o->nh3;
    stats_format_overview_line(line, sizeof(line), ui_str(STR_CHAN_LABEL_NH3_PPM), STR_CHAN_UNIT_NH3_PPM, m->have, m->mn, m->mx, m->avg);
    lv_label_set_text(s_overview_nh3_label, line);
    stats_overview_show(s_overview_nh3_label, o->has_nh3);
    return ok;
}

/* 2026-10-23(사용자 설계) — 탭하면 정밀 <-> 간이 교대(정밀이 기본, 간이는 백업). 통계 팝업을 다시 열면 정밀로 */
static void cb_overview_air_temp_tap(lv_event_t *e)
{
    (void)e;
    s_overview_air_temp_precise = !s_overview_air_temp_precise;
    refresh_stats_overview_panel();
}

static void cb_overview_air_humi_tap(lv_event_t *e)
{
    (void)e;
    s_overview_air_humi_precise = !s_overview_air_humi_precise;
    refresh_stats_overview_panel();
}

static void stats_graph_swipe_async_refresh(void *user_data);  /* 아래(스와이프 처리부)에 정의 */

static void cb_stats_scale_changed(lv_event_t *e)
{
    (void)e;
    s_stats_graph_offset = 0;  /* 2026-09-11 — 스케일 바꾸면 "지금" 창으로 되돌림(다른
                                   스케일에서의 오프셋을 그대로 들고 가면 혼란스러움) */
    /* 2026-09-12(원 설계 — 탭 값 박스는 "Scale dropdown change"에 사라져야 함) */
    if (s_stats_chart_tap_label) {
        lv_obj_add_flag(s_stats_chart_tap_label, LV_OBJ_FLAG_HIDDEN);
        s_stats_chart_tap_shown_series = -1;
    }
    refresh_stats_overview_panel();
    /* 2026-09-11(사용자 지적 — "스케일 변경 시 X축 라벨이 바뀌지 않아") — 그래프 자체 갱신은
     * 5틱에 한 번 도는 주기적 타이머라 스케일을 바꿔도 바로 안 반영됨. 스와이프와 동일하게
     * force_refresh + async로 즉시 반영 */
    s_stats_graph_force_refresh = true;
    lv_async_call(stats_graph_swipe_async_refresh, NULL);
}

/* 리턴값 false = SD 자체 오류(그 틱 중단) */
static bool refresh_stats_table(void)
{
    stats_record_t recs[STATS_STORE_PAGE_SIZE];
    uint32_t got = stats_store_read_page(s_stats_page_index, STATS_STORE_PAGE_SIZE,
                                          recs, STATS_STORE_PAGE_SIZE);
    if (got == 0 && stats_store_had_io_error()) return false;
    uint32_t total = stats_store_get_count();
    if (total == 0 && stats_store_had_io_error()) return false;
    uint32_t total_pages = (total + STATS_STORE_PAGE_SIZE - 1) / STATS_STORE_PAGE_SIZE;
    if (total_pages == 0) total_pages = 1;

    /* 2026-09-07 — 헤더(항목/값/시간)는 이제 테이블 밖(stats_table_header_row)에 고정으로
     * 따로 그림(사용자 지시: "스크롤 안되야되"), 테이블 자신은 데이터 행만 채움.
     * 2026-09-15(사용자 지시 — "현재 테이블을 2열로 보이고, 높이를 낮춘 후") — 항목/값/시간
     * 3칸짜리 열그룹을 좌우로 2벌(컬럼 0-2, 3-5) 두어서, 같은 20개 레코드를 절반(최대 10행)
     * 만으로 표시 — 세로로 한 행씩 아래로 늘어지던 걸 줄임 */
    uint32_t table_rows = (got + 1) / 2;
    lv_table_set_row_count(s_stats_table, table_rows > 0 ? table_rows : 1);
    if (got == 0) {
        lv_table_set_cell_value(s_stats_table, 0, 0, ui_str(STR_STATS_TABLE_EMPTY));
        for (int c = 1; c < 6; c++) lv_table_set_cell_value(s_stats_table, 0, c, "");
    } else {
        /* stats_store_read_page()는 파일에 쓰인 순서(오래된 것부터)로 채워서 돌려줌 —
         * 화면엔 최신이 위로 오게 역순으로 순회 */
        for (uint32_t i = 0; i < got; i++) {
            const stats_record_t *r = &recs[got - 1 - i];

            /* 2026-10-23(센서 중심 구조) — 항목 = 센싱 이름(사람이 보는 단위는 센싱 값, 사용자) */
            char display_name[48];
            stats_sensing_label(r->sensing, r->chan_type, r->attr, display_name, sizeof(display_name));

            ui_str_id_t label_id, unit_id;
            char item_buf[64];
            char value_buf[32];
            if (chan_type_to_strs(r->chan_type, &label_id, &unit_id)) {
                snprintf(item_buf, sizeof(item_buf), "%s", display_name);
                /* 2026-09-15(사용자 지시 — "값도 마찬가지... 총 자리수를 4개로 고정") */
                char num_buf[16];
                format_value_capped(num_buf, sizeof(num_buf), r->value);
                snprintf(value_buf, sizeof(value_buf), "%s%s", num_buf, ui_str(unit_id));
            } else {
                snprintf(item_buf, sizeof(item_buf), "%s", display_name);
                format_value_capped(value_buf, sizeof(value_buf), r->value);
            }

            struct tm tm_buf;
            time_t tt = (time_t)r->unix_time;
            localtime_r(&tt, &tm_buf);
            char time_buf[16];
            snprintf(time_buf, sizeof(time_buf), "%02u:%02u:%02u",
                     tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec);

            /* 2026-09-15(사용자 지시 — "아이템명이 길어지면 ...으로 표기"했는데도 "...이
             * 나옴에도 불구하고 word wrap 됨") — 여백을 더 줄이고(115->95), TEXT_CROP
             * 셀 컨트롤을 같이 걸어서 폭 계산이 조금 어긋나도 무조건 한 줄 높이로 고정
             * (lv_table.c 확인: CROP이면 행높이를 글꼴 line-height 하나로 못박음) */
            /* 2026-09-15 — 아이템 열 폭이 130->160으로 늘어난 만큼(+30) 잘림 여유도 같이 늘림 */
            trim_to_width(item_buf, ui_font_get(UI_FONT_SIZE_18), 125);
            /* 2026-10-05(사용자 선호 — 왼쪽이 꽉 차면 오른쪽이 차는 형태) — 예전엔 왼쪽·오른쪽이 번갈아 찼음 */
            uint32_t row = (i < table_rows) ? i : i - table_rows;
            uint32_t col_base = (i < table_rows) ? 0 : 3;
            lv_table_set_cell_value(s_stats_table, row, col_base + 0, item_buf);
            lv_table_set_cell_value(s_stats_table, row, col_base + 1, value_buf);
            lv_table_set_cell_value(s_stats_table, row, col_base + 2, time_buf);
            for (uint32_t c = 0; c < 3; c++) {
                lv_table_set_cell_ctrl(s_stats_table, row, col_base + c, LV_TABLE_CELL_CTRL_TEXT_CROP);
            }
        }
        /* got가 홀수면 마지막 행 오른쪽 3칸이 이전 페이지 값 잔상으로 남을 수 있어 비움 */
        if (got % 2 == 1) {
            uint32_t last_row = (got - 1) / 2;
            lv_table_set_cell_value(s_stats_table, last_row, 3, "");
            lv_table_set_cell_value(s_stats_table, last_row, 4, "");
            lv_table_set_cell_value(s_stats_table, last_row, 5, "");
        }
    }

    uint32_t displayed_page = s_stats_page_index + 1;
    char page_buf[32];
    snprintf(page_buf, sizeof(page_buf), ui_str(STR_STATS_PAGE_FMT),
             (unsigned long)displayed_page, (unsigned long)total_pages);
    lv_label_set_text(s_stats_page_label, page_buf);

    bool can_prev = (s_stats_page_index + 1) < total_pages;  /* 더 오래된 페이지 있음 */
    bool can_next = (s_stats_page_index > 0);                /* 더 최신 페이지 있음 */
    if (can_prev) lv_obj_remove_state(s_stats_prev_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_stats_prev_btn, LV_STATE_DISABLED);
    if (can_next) lv_obj_remove_state(s_stats_next_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_stats_next_btn, LV_STATE_DISABLED);
    if (can_prev) lv_obj_remove_state(s_stats_jump_prev_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_stats_jump_prev_btn, LV_STATE_DISABLED);
    if (can_next) lv_obj_remove_state(s_stats_jump_next_btn, LV_STATE_DISABLED);
    else          lv_obj_add_state(s_stats_jump_next_btn, LV_STATE_DISABLED);
    return true;
}

/* 2026-09-11(그래프 재설계 항목5) — 스케일에 맞는 간격으로 X축 아래 상대시각 라벨을 배치.
 * 라벨 위치는 챠트의 실제 픽셀 좌표를 기준으로 계산(오프셋과 무관 — 라벨은 항상 "이
 * 창의 오른쪽 끝(0)"부터 "왼쪽 끝(-전체스케일)"까지의 상대 표기이므로, 절대시각/오프셋에
 * 의존하지 않음 — 그래야 과거로 스와이프해도 라벨이 안 헷갈림) */
/* 2026-09-11(사용자 지적 — "X legend가 잘못 구현됬어") — 오프셋으로 과거 창을 보고 있을 때도
 * 이 함수가 offset을 몰라서 오른쪽 끝을 항상 "0"(지금)으로 라벨링하고 있었음. offset_sec을
 * 받아 모든 라벨에 더해서, 실제 "지금부터 얼마나 전"인지를 보여주게 고침 */
static void refresh_stats_graph_x_labels(uint16_t scale_idx, uint32_t offset_sec)
{
    if (!s_stats_graph_xaxis_row) return;
    uint32_t scale_sec = STATS_SCALE_SECONDS[scale_idx];
    uint32_t step = s_stats_xaxis_interval_sec[scale_idx];
    int label_count = (int)(scale_sec / step) + 1;
    if (label_count > STATS_GRAPH_X_LABEL_MAX) label_count = STATS_GRAPH_X_LABEL_MAX;

    lv_area_t row_coords;
    lv_obj_get_coords(s_stats_graph_xaxis_row, &row_coords);
    int32_t row_w = row_coords.x2 - row_coords.x1;

    for (int i = 0; i < STATS_GRAPH_X_LABEL_MAX; i++) {
        if (!s_stats_graph_x_labels[i]) continue;
        if (i >= label_count) {
            lv_obj_add_flag(s_stats_graph_x_labels[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_remove_flag(s_stats_graph_x_labels[i], LV_OBJ_FLAG_HIDDEN);

        /* 2026-09-11(사용자 지적 — "X축 라벨이 왼쪽 한 곳에 뭉쳐서 표기돼") — 방금 추가한
         * offset_sec을 좌표 계산에도 같이 넣어버린 게 원인. 화면상 위치는 "이 창 안에서
         * 오른쪽 끝에서 얼마나 왼쪽인지"(i*step, 창 폭 기준)만으로 정해야 하고, offset은
         * 텍스트(실제 "지금부터 몇 전"인지)에만 더해야 함 — 섞으면 offset>0일 때 분수가
         * 1을 넘어 px가 음수가 되고, 전부 x=0으로 클램프되어 왼쪽에 뭉침 */
        uint32_t seconds_in_window = (uint32_t)i * step;
        uint32_t seconds_ago = seconds_in_window + offset_sec;
        float frac_from_right = (float)seconds_in_window / (float)scale_sec;
        int32_t px = (int32_t)((1.0f - frac_from_right) * (float)row_w);

        char buf[16];
        if (seconds_ago == 0) {
            snprintf(buf, sizeof(buf), "0");
        } else if (step % 86400 == 0) {
            snprintf(buf, sizeof(buf), "-%ud", (unsigned)(seconds_ago / 86400));
        } else if (step % 3600 == 0) {
            snprintf(buf, sizeof(buf), "-%uh", (unsigned)(seconds_ago / 3600));
        } else {
            snprintf(buf, sizeof(buf), "-%um", (unsigned)(seconds_ago / 60));
        }
        lv_label_set_text(s_stats_graph_x_labels[i], buf);
        /* 오른쪽 끝(i=0) 라벨은 폭 안 벗어나게 오른쪽 정렬, 나머지는 중앙정렬 근사 */
        int32_t lbl_w = lv_obj_get_width(s_stats_graph_x_labels[i]);
        int32_t x = px - lbl_w / 2;
        if (x + lbl_w > row_w) x = row_w - lbl_w;
        if (x < 0) x = 0;
        lv_obj_set_pos(s_stats_graph_x_labels[i], x, 0);
    }
}

/* 2026-09-15(사용자 설계 — 그래프 결측/추세선 대화) — 슬롯 하나의 추세값을 주변 실측
 * 버킷값 중 가장 가까운 최대 STATS_GRAPH_REGR_N개로 국소 최소제곱 2차회귀해서 구함.
 * 실측값을 정확히 지나지 않고 문맥(양옆)에 맞게 눌리는 진짜 추세선(사용자 지시: "꼭지점
 * 밑에서 꺽이는 포물선") — 3점을 정확히 지나는 라그랑주 보간과 달리, N개 초과결정
 * (overdetermined) 최소제곱이라 피크가 주변 문맥에 맞게 스무딩됨. x=슬롯인덱스-slot으로
 * 중심화해서 풀면 구하려는 값(x=0에서의 y)이 정규방정식의 상수항 c 하나뿐이라 a,b는
 * 안 풀어도 됨(Cramer's rule, 3x3). out_nearest_dist=가장 가까운 실측 슬롯까지 거리
 * (슬롯 단위, 실선/저신뢰 판단용). 반환값 false = 이 창에 실측값이 하나도 없음 */
static bool stats_graph_local_trend(const bool has[], const float vals[], int point_count,
                                     int slot, int *out_nearest_dist, float *out_value)
{
    int idx_used[STATS_GRAPH_REGR_N];
    int used = 0;
    int nearest = -1;

    for (int radius = 0; radius < point_count && used < STATS_GRAPH_REGR_N; radius++) {
        int lo = slot - radius;
        int hi = slot + radius;
        if (lo == hi) {
            if (lo >= 0 && lo < point_count && has[lo]) {
                idx_used[used++] = lo;
                if (nearest < 0) nearest = radius;
            }
            continue;
        }
        if (lo >= 0 && lo < point_count && has[lo] && used < STATS_GRAPH_REGR_N) {
            idx_used[used++] = lo;
            if (nearest < 0) nearest = radius;
        }
        if (hi >= 0 && hi < point_count && has[hi] && used < STATS_GRAPH_REGR_N) {
            idx_used[used++] = hi;
            if (nearest < 0) nearest = radius;
        }
    }
    if (used == 0) return false;
    if (out_nearest_dist) *out_nearest_dist = nearest;

    if (used < 3) {
        double sum = 0.0;
        for (int k = 0; k < used; k++) sum += (double)vals[idx_used[k]];
        *out_value = (float)(sum / used);
        return true;
    }

    double Sx0 = (double)used, Sx1 = 0, Sx2 = 0, Sx3 = 0, Sx4 = 0, Sy0 = 0, Sy1 = 0, Sy2 = 0;
    for (int k = 0; k < used; k++) {
        double x  = (double)(idx_used[k] - slot);
        double y  = (double)vals[idx_used[k]];
        double x2 = x * x, x3 = x2 * x, x4 = x2 * x2;
        Sx1 += x; Sx2 += x2; Sx3 += x3; Sx4 += x4;
        Sy0 += y; Sy1 += x * y; Sy2 += x2 * y;
    }
    double M[3][3] = { {Sx0, Sx1, Sx2}, {Sx1, Sx2, Sx3}, {Sx2, Sx3, Sx4} };
    double R[3] = { Sy0, Sy1, Sy2 };
    double det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
               - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
               + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    if (fabs(det) < 1e-9) {
        double sum = 0.0;
        for (int k = 0; k < used; k++) sum += (double)vals[idx_used[k]];
        *out_value = (float)(sum / used);
        return true;
    }
    double detc = R[0]    * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
                - M[0][1] * (R[1]    * M[2][2] - M[1][2] * R[2])
                + M[0][2] * (R[1]    * M[2][1] - M[1][1] * R[2]);
    *out_value = (float)(detc / det);
    return true;
}

/* 2026-09-15(사용자 설계 — "온습도/Agar/가스 이렇게 세가지로 나눠서 선택") — 그래프가 이제
 * 고정 4계열(온도/습도/CO2/암모니아)이 아니라, 선택된 그룹에 따라 런타임에 슬롯이 채워짐.
 * STATS_GRAPH_SERIES_COUNT는 "고정 계열 수"가 아니라 "동시 표시 가능한 최대 슬롯 수"로
 * 의미가 바뀜(Agar 최대 4개 제한과 값이 같아 그대로 재사용) — lv_chart_series_t/체크박스/
 * min·max 라벨은 이 개수만큼 미리 만들어두고(아래 build_stats_tab), 그룹이 바뀔 때마다
 * 재사용(relabel/recolor/보이기·숨기기)만 함 — LVGL 오브젝트를 매번 새로 만들고 지우지
 * 않음(이번 세션 내내 겪은 malloc 관련 문제들을 감안한 저위험 선택) */
/* 2026-10-23(사용자 설계) — 그래프 묶음: 온도(공기 온습도 + 배지 온도), 가스(이산화탄소·암모니아) */
/* 2026-11-14(사용자 설계 — 그래프 보기) — 1단: 묶음 [T/H][Gas][Basic](기기가 있는 것만). T/H면 [Kind][Device], Kind면 [AirT][AirH][AgarT],
 * Device면 보드 별명 단추. 2단: 선 이름(legend — 누르지 않음, 켜고 끄기 없음) */
enum { STATS_CAT_TH, STATS_CAT_GAS, STATS_CAT_BASIC, STATS_CAT_COUNT };
enum { STATS_TH_KIND, STATS_TH_DEVICE, STATS_TH_MODE_COUNT };
enum { STATS_KIND_AIRT, STATS_KIND_AIRH, STATS_KIND_AGART, STATS_KIND_COUNT };
#define STATS_DEV_MAX   4                      /* 기기별 보드 단추 수 */
#define STATS_PAGE_BTNS 4                      /* 1단 오른쪽 단추(종류 3 또는 보드 STATS_DEV_MAX) */
/* 보기(고른 것) + 지금 있는 묶음·보드 — 콘 화면(s_stats_view)과 웹 요청(ui_main_stats_graph)이 따로 가짐 */
typedef struct {
    uint8_t cat, mode, kind;
    bool    dev_chosen;
    uint8_t dev_mac[6];                        /* 기기별에서 고른 보드 */
    bool    cat_has[STATS_CAT_COUNT];
    int     dev_count;
    uint8_t dev_list[STATS_DEV_MAX][6];
} stats_view_t;
static stats_view_t s_stats_view = { .cat = STATS_CAT_TH, .mode = STATS_TH_KIND, .kind = STATS_KIND_AIRT };

/* 그래프 선 하나 — 센싱 하나(chain) 또는 같은 화면 센싱 선들의 평균(avg, mem[] = 슬롯 번호) */
typedef struct {
    uint8_t       chan;
    bool          avg;
    uint8_t       nmem;
    uint8_t       mem[STATS_AGAR_MAX_SLOTS];
    stats_chain_t chain;
    uint32_t      rgb;
    char          label[48];                    /* 콘 화면 이름(별명은 로마자) */
    char          kn[12];                       /* 종류 이름(T, H, Agar1, 평균선은 T·H·Agar) — 비면 옛 이름(웹이 attr로 만듦) */
    bool          use_alias;                    /* 이름 = 별명 + kn */
    uint8_t       mac[6];                       /* use_alias일 때 그 보드(웹은 한글 별명으로) */
} stats_gslot_t;
static stats_gslot_t *s_gslot = NULL;          /* PSRAM, STATS_GRAPH_SERIES_COUNT(처음 그릴 때 할당) */
static stats_chain_t *s_gtmp = NULL;           /* PSRAM, STATS_AGAR_MAX_SLOTS — 슬롯을 만들 때 잠깐 */
static int     s_stats_slot_count = 0;
static uint32_t s_stats_applied_rgb[STATS_GRAPH_SERIES_COUNT];   /* 지금 위젯에 걸린 색(바뀔 때만 스타일을 다시 씀), 0xFFFFFFFF = 없음 */


/* 2026-10-03(웹 통계) — 슬롯 하나의 칸 값·창 최소/최대·국소 추세·저신뢰 계산만 따로(refresh_stats_graph에서 꺼냄) —
 * 콘 그래프와 웹이 같이 씀. 칸 위치는 창의 시작·칸 폭 기준 */
static void stats_graph_series_finish(const stats_window_t *w, uint8_t chan_type, uint32_t interval_sec, ui_stats_series_t *d);

/* 2026-11-14 — 센싱(사슬)의 지금 보드 측정 주기(초). 보드가 없으면 0 */
static uint32_t stats_chain_interval(const stats_chain_t *ch)
{
    uint8_t board[6];
    if (ch->n > 0 && sreg_sensing_board(ch->sensing[0], board)) return device_config_get_sens_sample_interval_sec(board);
    return 0;
}

static void stats_graph_series_compute(const stats_window_t *w, const stats_chain_t *ch, uint8_t chan_type, ui_stats_series_t *d)
{
    for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) { d->has[i] = false; d->vals[i] = 0.0f; d->part[i] = false; }
    for (uint32_t i = 0; i < w->nb; i++) {
        if (w->b_series[i] == 0xFF) continue;
        if (!stats_chain_has_series(ch, w->b_series[i])) continue;
        long slot_l = ((long)w->b[i].bucket_start_unix - (long)w->start) / (long)w->bucket_width;
        if (slot_l < 0 || slot_l >= STATS_GRAPH_POINT_COUNT) continue;
        d->has[slot_l] = true;
        d->vals[slot_l] = w->b[i].avg_value;
    }
    stats_graph_series_finish(w, chan_type, stats_chain_interval(ch), d);
}

/* 2026-11-14(사용자 결정 — 평균은 들어온 값만, 릴레이와 같게) — 칸마다 그때 값이 있는 센싱만 평균. 센싱의 값은 그 칸의 실측, 실측이
 * 없으면 측정 사이(빠짐이 아님)일 때 그 센싱의 추세값(릴레이가 마지막 값을 쓰는 것과 같음). 빠진 센싱(저신뢰·값 없음)이 있는 칸은
 * part(점선). mem = 같은 화면의 센싱 슬롯 계산 결과(이미 계산됨) */
static void stats_graph_avg_compute(const stats_window_t *w, const ui_stats_series_t *const mem[], int n, uint8_t chan_type,
                                    uint32_t interval_sec, ui_stats_series_t *d)
{
    for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) {
        float sum = 0.0f;
        int cnt = 0;
        for (int m = 0; m < n; m++) {
            const ui_stats_series_t *a = mem[m];
            if (a->has[i])                          { sum += a->vals[i]; cnt++; }
            else if (a->trend_has[i] && !a->low[i]) { sum += a->trend[i]; cnt++; }
        }
        d->has[i] = cnt > 0;
        d->vals[i] = cnt ? sum / (float)cnt : 0.0f;
        d->part[i] = cnt > 0 && cnt < n;
    }
    stats_graph_series_finish(w, chan_type, interval_sec, d);
}

/* 칸 값(has/vals)에서 창 최소·최대, 국소 추세, 저신뢰 */
static void stats_graph_series_finish(const stats_window_t *w, uint8_t chan_type, uint32_t interval_sec, ui_stats_series_t *d)
{
    /* 2026-09-11 — 스와이프로 지금이 아닌 다른 창을 볼 수 있게 되면서, 항상 이 창에서 받아온 값들로 직접 min/max 계산 */
    d->have_range = false;
    d->mn = d->mx = 0.0f;
    for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) {
        if (!d->has[i]) continue;
        if (!d->have_range) { d->mn = d->mx = d->vals[i]; d->have_range = true; }
        else {
            if (d->vals[i] < d->mn) d->mn = d->vals[i];
            if (d->vals[i] > d->mx) d->mx = d->vals[i];
        }
    }
    /* 축 넓히기(최소 폭)는 같은 단위끼리 축을 합친 뒤에(stats_graph_unify_axes) */
    float min_span_unused;
    chan_type_axis(chan_type, &min_span_unused, &d->dec);
    /* 2026-10-28 — 이 계열(센싱)의 지금 보드 측정 주기(interval_sec). 보드가 없으면 0(옛 기준) */
    uint32_t missing_sec = interval_sec * STATS_GRAPH_MISSING_FACTOR;
    /* 슬롯마다 추세값/저신뢰 여부. 주기를 알면: 그 슬롯이 든 빈 구간(앞뒤 실측 칸 사이, 한쪽만 있으면 그 실측 칸까지)에서 확실히
     * 비어 있던 시간(사이 빈 칸 수 × 칸 폭 — 칸이 넓은 스케일에서 진행 중인 마지막 칸을 빠짐으로 보지 않게)이 missing_sec보다
     * 길면 저신뢰. 모르면: 근처 실측이 STATS_GRAPH_LOW_SUPPORT_SLOTS보다 멀면 저신뢰 */
    int prev_has = -1;
    for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) {
        int nearest_dist = -1;
        d->trend[i] = 0.0f;
        d->trend_has[i] = stats_graph_local_trend(d->has, d->vals, STATS_GRAPH_POINT_COUNT, (int)i, &nearest_dist, &d->trend[i]);
        if (d->has[i]) prev_has = (int)i;
        if (!d->trend_has[i]) { d->low[i] = false; continue; }
        if (missing_sec == 0) { d->low[i] = nearest_dist > STATS_GRAPH_LOW_SUPPORT_SLOTS; continue; }
        if (d->has[i]) { d->low[i] = false; continue; }
        int next_has = -1;
        for (uint32_t j = i + 1; j < STATS_GRAPH_POINT_COUNT; j++) if (d->has[j]) { next_has = (int)j; break; }
        uint32_t span_slots;
        if (prev_has >= 0 && next_has >= 0) span_slots = (uint32_t)(next_has - prev_has);
        else if (prev_has >= 0)             span_slots = i - (uint32_t)prev_has;
        else                                span_slots = (uint32_t)next_has - i;
        d->low[i] = (span_slots - 1) * w->bucket_width > missing_sec;
    }
    /* 2026-10-28(사용자 지적 — 3d 암모니아 마지막 측정 뒤 추세가 0.02 → 4.81까지 치솟음) — 2차 회귀는 거리 제한이 없어 빈 구간
     * 멀리까지 포물선을 늘려 그렸음. 점선(저신뢰) 칸은 회귀값 대신: 앞뒤 실측이 다 있으면 둘을 잇는 직선, 한쪽만 있으면 그 값 그대로 */
    for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) {
        if (!d->low[i] || !d->trend_has[i]) continue;
        int p = -1, n = -1;
        for (int j = (int)i - 1; j >= 0; j--) if (d->has[j]) { p = j; break; }
        for (uint32_t j = i + 1; j < STATS_GRAPH_POINT_COUNT; j++) if (d->has[j]) { n = (int)j; break; }
        if (p >= 0 && n >= 0) d->trend[i] = d->vals[p] + (d->vals[n] - d->vals[p]) * (float)((int)i - p) / (float)(n - p);
        else if (p >= 0)      d->trend[i] = d->vals[p];
        else if (n >= 0)      d->trend[i] = d->vals[n];
    }
}

/* 2026-10-28(사용자 결정) — 실측 폭이 측정량의 최소 폭(chan_type_axis)보다 좁으면 그 폭까지 넓힘 — 작은 흔들림(예: 암모니아
 * 0.01ppm)이 그래프 높이 전체로 부풀지 않게. 위아래 같게 넓히되, 데이터가 넘지 않은 0은 축도 넘지 않음(남는 폭은 반대쪽으로) */
static void stats_graph_widen(ui_stats_series_t *d, uint8_t chan_type)
{
    float min_span;
    uint8_t dec;
    chan_type_axis(chan_type, &min_span, &dec);
    float need = min_span - (d->mx - d->mn);
    if (d->have_range && need > 0.0f) {
        float lo = d->mn - need / 2.0f, hi = d->mx + need / 2.0f;
        if (d->mn >= 0.0f && lo < 0.0f) { hi -= lo; lo = 0.0f; }
        if (d->mx <= 0.0f && hi > 0.0f) { lo -= hi; hi = 0.0f; }
        d->mn = lo;
        d->mx = hi;
    }
}

/* 2026-11-14(사용자 결정 — 같은 단위는 같은 축: 온도끼리, 습도끼리) — 같은 측정량(chan_type) 슬롯들의 축을 창 실측 최소·최대의
 * 합으로 맞추고 최소 폭까지 넓힘. 그 측정량에 실측이 하나라도 있으면 그 측정량의 모든 슬롯이 같은 축을 가짐(have_range) */
static void stats_graph_unify_axes(ui_stats_series_t *const d[], const uint8_t chan[], int n)
{
    for (int a = 0; a < n; a++) {
        bool first = true;
        for (int b = 0; b < a; b++) if (chan[b] == chan[a]) first = false;
        if (!first) continue;
        bool have = false;
        float mn = 0.0f, mx = 0.0f;
        for (int b = a; b < n; b++) {
            if (chan[b] != chan[a] || !d[b]->have_range) continue;
            if (!have) { mn = d[b]->mn; mx = d[b]->mx; have = true; }
            else { if (d[b]->mn < mn) mn = d[b]->mn; if (d[b]->mx > mx) mx = d[b]->mx; }
        }
        for (int b = a; b < n; b++) {
            if (chan[b] != chan[a]) continue;
            d[b]->have_range = have;
            d[b]->mn = mn;
            d[b]->mx = mx;
            stats_graph_widen(d[b], chan[b]);
        }
    }
}

/* 2026-10-28 — 축 값 라벨: dec 자리까지(LVGL에 %f가 없어 정수로 나눠 찍음) */
static void stats_graph_format_axis(float v, uint8_t dec, const char *unit, char *buf, size_t n)
{
    int p = 1;
    for (uint8_t k = 0; k < dec; k++) p *= 10;
    int sc = (int)(fabsf(v) * p + 0.5f);
    const char *sign = (v < 0.0f && sc) ? "-" : "";
    if (dec) snprintf(buf, n, "%s%d.%0*d%s", sign, sc / p, (int)dec, sc % p, unit);
    else     snprintf(buf, n, "%s%d%s", sign, sc, unit);
}

/* 2026-11-14 — 선 이름. with_alias: "별명 T"·"별명 Agar1"(종류별), 아니면 "T"·"Agar1"(기기별 — 단추가 보드). 보드가 없는 옛
 * 기록·가스는 예전 이름(kn 비움). 웹은 kn·mac으로 한글 별명 이름을 만듦 */
static void stats_gslot_name(stats_gslot_t *g, bool with_alias)
{
    uint16_t id = g->chain.sensing[0];
    sreg_sensing_t sg;
    g->kn[0] = '\0';
    g->use_alias = false;
    if (!sreg_get_sensing(id, &sg)) { snprintf(g->label, sizeof(g->label), "#%u", (unsigned)id); return; }
    bool sub = sg.where == SENSING_WHERE_SUBSTRATE && sg.what == SENSOR_CHAN_TEMP_C;
    bool air = sg.where == SENSING_WHERE_AIR && (sg.what == SENSOR_CHAN_TEMP_C || sg.what == SENSOR_CHAN_HUMI_PCT);
    uint8_t mac[6];
    bool board = sreg_sensing_board(id, mac);
    if ((!sub && !air) || (with_alias && !board)) {
        stats_sensing_label(sg.id, sg.what, stats_sensing_attr(&sg), g->label, sizeof(g->label));
        return;
    }
    if (sub) snprintf(g->kn, sizeof(g->kn), ui_str(STR_GRAPH_AGAR_FMT), board ? stats_substrate_index_on_board(&sg, mac) : (sg.ordinal ? sg.ordinal : 1));
    else     snprintf(g->kn, sizeof(g->kn), "%s", ui_str(sg.what == SENSOR_CHAN_TEMP_C ? STR_GRAPH_AIRT : STR_GRAPH_AIRH));
    if (!with_alias) { snprintf(g->label, sizeof(g->label), "%s", g->kn); return; }
    g->use_alias = true;
    memcpy(g->mac, mac, 6);
    char bl[32];   /* 31 + 1 + 11 < label 48 */
    board_label(mac, bl, sizeof(bl));
    snprintf(g->label, sizeof(g->label), "%s %s", bl, g->kn);
}

/* 이 보기의 센싱들을 선으로 — board가 있으면 그 보드의 센싱만. 색은 colors[] 순서(모자라면 마지막 색, NONE = 검정).
 * tmp = 사슬 버퍼(STATS_AGAR_MAX_SLOTS, 부르는 쪽 것) */
static int stats_page_add(stats_gslot_t *out, int n, stats_chain_t *tmp, const stats_window_t *w, stats_view_group_t grp, uint8_t chan,
                          bool prec, const uint8_t *board, bool with_alias, const lv_palette_t *colors, int ncolors)
{
    int k = stats_build_chains(w, grp, chan, prec, tmp, STATS_AGAR_MAX_SLOTS);
    int ci = 0;
    for (int i = 0; i < k && n < STATS_GRAPH_SERIES_COUNT; i++) {
        if (board) {
            uint8_t m[6];
            if (!sreg_sensing_board(tmp[i].sensing[0], m) || memcmp(m, board, 6) != 0) continue;
        }
        stats_gslot_t *g = &out[n++];
        memset(g, 0, sizeof(*g));
        g->chan = chan;
        g->chain = tmp[i];
        lv_palette_t pc = colors[ci < ncolors ? ci : ncolors - 1];
        ci++;
        g->rgb = lv_color_to_u32(pc == LV_PALETTE_NONE ? lv_color_black() : lv_palette_main(pc)) & 0xFFFFFFu;
        stats_gslot_name(g, with_alias);
    }
    return n;
}

/* first부터 n 앞까지의 센싱 선들의 평균선 — 선이 2개 이상일 때만(사용자 결정: 1대면 평균 필요 없음) */
static int stats_page_add_avg(stats_gslot_t *out, int n, int first, uint8_t chan, lv_color_t c, ui_str_id_t kind)
{
    int members = n - first;
    if (members < 2 || n >= STATS_GRAPH_SERIES_COUNT) return n;
    stats_gslot_t *g = &out[n];
    memset(g, 0, sizeof(*g));
    g->chan = chan;
    g->avg = true;
    g->nmem = (uint8_t)(members > STATS_AGAR_MAX_SLOTS ? STATS_AGAR_MAX_SLOTS : members);
    for (int i = 0; i < g->nmem; i++) g->mem[i] = (uint8_t)(first + i);
    g->rgb = lv_color_to_u32(c) & 0xFFFFFFu;
    snprintf(g->kn, sizeof(g->kn), "%s", ui_str(kind));
    snprintf(g->label, sizeof(g->label), ui_str(STR_GRAPH_AVG_FMT), g->kn);
    return n + 1;
}

/* 지금 있는 센싱으로 묶음 유무(1단 단추)와 기기별 보드 목록(공기 정밀 번호순, 공기 정밀이 없는 보드는 뒤). 고른 묶음·보드가 없어졌으면
 * 있는 것으로 바꿈 */
static void stats_graph_scan(stats_view_t *v)
{
    for (int c = 0; c < STATS_CAT_COUNT; c++) v->cat_has[c] = false;
    v->dev_count = 0;
    sreg_sensing_t *list = heap_caps_malloc(sizeof(sreg_sensing_t) * SREG_MAX_SENSINGS, MALLOC_CAP_SPIRAM);
    if (!list) return;
    int nl = sreg_list_sensings(list, SREG_MAX_SENSINGS);
    int key[STATS_DEV_MAX];
    for (int i = 0; i < nl; i++) {
        const sreg_sensing_t *g = &list[i];
        bool air = g->where == SENSING_WHERE_AIR && (g->what == SENSOR_CHAN_TEMP_C || g->what == SENSOR_CHAN_HUMI_PCT);
        bool sub = g->where == SENSING_WHERE_SUBSTRATE && g->what == SENSOR_CHAN_TEMP_C;
        if (g->what == SENSOR_CHAN_CO2_PPM || g->what == SENSOR_CHAN_NH3_PPM) v->cat_has[STATS_CAT_GAS] = true;
        if (air && !g->precise) v->cat_has[STATS_CAT_BASIC] = true;
        if (!((air && g->precise) || sub)) continue;
        v->cat_has[STATS_CAT_TH] = true;
        uint8_t mac[6];
        if (!sreg_sensing_board(g->id, mac)) continue;
        int k = (air ? 0 : 100) + g->ordinal;
        int d = 0;
        while (d < v->dev_count && memcmp(v->dev_list[d], mac, 6) != 0) d++;
        if (d < v->dev_count) { if (k < key[d]) key[d] = k; continue; }
        if (v->dev_count >= STATS_DEV_MAX) continue;
        memcpy(v->dev_list[d], mac, 6);
        key[d] = k;
        v->dev_count++;
    }
    heap_caps_free(list);
    for (int a = 1; a < v->dev_count; a++) {   /* 번호순 */
        for (int b = a; b > 0 && key[b - 1] > key[b]; b--) {
            int tk = key[b]; key[b] = key[b - 1]; key[b - 1] = tk;
            uint8_t tm[6];
            memcpy(tm, v->dev_list[b], 6); memcpy(v->dev_list[b], v->dev_list[b - 1], 6); memcpy(v->dev_list[b - 1], tm, 6);
        }
    }
    if (v->cat >= STATS_CAT_COUNT) v->cat = STATS_CAT_TH;
    if (v->mode >= STATS_TH_MODE_COUNT) v->mode = STATS_TH_KIND;
    if (v->kind >= STATS_KIND_COUNT) v->kind = STATS_KIND_AIRT;
    /* 고른 묶음이 없어졌으면 T/H, Basic, Gas 순으로 있는 것. 고른 보드가 없어졌으면 첫 보드 */
    if (!v->cat_has[v->cat]) {
        static const uint8_t s_pref[STATS_CAT_COUNT] = { STATS_CAT_TH, STATS_CAT_BASIC, STATS_CAT_GAS };
        for (int c = 0; c < STATS_CAT_COUNT; c++) if (v->cat_has[s_pref[c]]) { v->cat = s_pref[c]; break; }
    }
    bool found = false;
    for (int d = 0; d < v->dev_count && v->dev_chosen; d++) if (memcmp(v->dev_list[d], v->dev_mac, 6) == 0) found = true;
    if (!found && v->dev_count > 0) { memcpy(v->dev_mac, v->dev_list[0], 6); v->dev_chosen = true; }
    if (v->dev_count == 0) v->dev_chosen = false;
}

/* 2026-11-14(사용자 설계) — 보기(묶음·종류/기기·페이지)의 선들. 콘 화면과 웹이 같이 씀. 색: 공기 온도 빨강·주황·평균 짙은 빨강,
 * 습도 파랑·하늘·평균 남색, 배지 초록·연두·갈색·보라·평균 검정, 기기별 T 빨강·H 파랑·배지 초록·연두·평균 검정, CO2 검정,
 * 암모니아 짙은 노랑. 반환: 선 수 */
static int stats_graph_build_page(const stats_window_t *w, stats_view_t *v, stats_gslot_t *o, stats_chain_t *tmp)
{
    static const lv_palette_t s_t[2]   = { LV_PALETTE_RED, LV_PALETTE_ORANGE };
    static const lv_palette_t s_h[2]   = { LV_PALETTE_BLUE, LV_PALETTE_LIGHT_BLUE };
    static const lv_palette_t s_sub[4] = { LV_PALETTE_GREEN, LV_PALETTE_LIGHT_GREEN, LV_PALETTE_BROWN, LV_PALETTE_PURPLE };
    static const lv_palette_t s_red[1] = { LV_PALETTE_RED }, s_blue[1] = { LV_PALETTE_BLUE };
    static const lv_palette_t s_blk[1] = { LV_PALETTE_NONE };   /* 검정 */
    static const lv_palette_t s_yel[1] = { LV_PALETTE_YELLOW };
    stats_graph_scan(v);
    int n = 0, f;
    if (v->cat == STATS_CAT_TH && !v->cat_has[STATS_CAT_TH]) {
        n = 0;   /* 아무 기기도 없음 */
    } else if (v->cat == STATS_CAT_TH && v->mode == STATS_TH_KIND) {
        f = n;
        if (v->kind == STATS_KIND_AIRT) {
            n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_TEMP_C, true, NULL, true, s_t, 2);
            n = stats_page_add_avg(o, n, f, SENSOR_CHAN_TEMP_C, lv_palette_darken(LV_PALETTE_RED, 4), STR_GRAPH_AIRT);
        } else if (v->kind == STATS_KIND_AIRH) {
            n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_HUMI_PCT, true, NULL, true, s_h, 2);
            n = stats_page_add_avg(o, n, f, SENSOR_CHAN_HUMI_PCT, lv_palette_darken(LV_PALETTE_INDIGO, 4), STR_GRAPH_AIRH);
        } else {
            n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AGAR, SENSOR_CHAN_TEMP_C, false, NULL, true, s_sub, 4);
            n = stats_page_add_avg(o, n, f, SENSOR_CHAN_TEMP_C, lv_color_black(), STR_GRAPH_AGAR);
        }
    } else if (v->cat == STATS_CAT_TH) {
        if (v->dev_chosen) {
            n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_TEMP_C, true, v->dev_mac, false, s_red, 1);
            n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_HUMI_PCT, true, v->dev_mac, false, s_blue, 1);
            f = n;
            n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AGAR, SENSOR_CHAN_TEMP_C, false, v->dev_mac, false, s_sub, 2);
            n = stats_page_add_avg(o, n, f, SENSOR_CHAN_TEMP_C, lv_color_black(), STR_GRAPH_AGAR);
        }
    } else if (v->cat == STATS_CAT_BASIC) {
        n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_TEMP_C, false, NULL, false, s_red, 1);
        n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_AIR, SENSOR_CHAN_HUMI_PCT, false, NULL, false, s_blue, 1);
    } else {
        n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_GAS, SENSOR_CHAN_CO2_PPM, false, NULL, false, s_blk, 1);
        f = n;
        n = stats_page_add(o, n, tmp, w, STATS_VIEW_GROUP_GAS, SENSOR_CHAN_NH3_PPM, false, NULL, false, s_yel, 1);
        if (n > f) o[n - 1].rgb = lv_color_to_u32(lv_palette_darken(LV_PALETTE_YELLOW, 2)) & 0xFFFFFFu;   /* 짙은 노랑 */
    }
    return n;
}

/* 선들의 칸 값·추세·저신뢰 — 센싱 선 먼저, 평균선은 그 결과로. 같은 단위끼리 축을 합침. 콘 화면과 웹이 같이 씀 */
static void stats_graph_compute_page(const stats_window_t *w, const stats_gslot_t *gs, int n, ui_stats_series_t *const ser[])
{
    uint8_t chan[STATS_GRAPH_SERIES_COUNT];
    for (int s = 0; s < n; s++) {
        chan[s] = gs[s].chan;
        if (!gs[s].avg) stats_graph_series_compute(w, &gs[s].chain, chan[s], ser[s]);
    }
    for (int s = 0; s < n; s++) {
        const stats_gslot_t *g = &gs[s];
        if (!g->avg) continue;
        const ui_stats_series_t *mem[STATS_AGAR_MAX_SLOTS];
        uint32_t iv = 0;
        for (int m = 0; m < g->nmem; m++) {
            mem[m] = ser[g->mem[m]];
            uint32_t mi = stats_chain_interval(&gs[g->mem[m]].chain);
            if (mi && (!iv || mi < iv)) iv = mi;
        }
        stats_graph_avg_compute(w, mem, g->nmem, g->chan, iv, ser[s]);
    }
    stats_graph_unify_axes(ser, chan, n);
}

/* 콘 화면의 지금 보기 */
static void stats_graph_build_slots(const stats_window_t *w)
{
    if (!s_gslot) s_gslot = heap_caps_calloc(STATS_GRAPH_SERIES_COUNT, sizeof(stats_gslot_t), MALLOC_CAP_SPIRAM);
    if (!s_gtmp) s_gtmp = heap_caps_calloc(STATS_AGAR_MAX_SLOTS, sizeof(stats_chain_t), MALLOC_CAP_SPIRAM);
    s_stats_slot_count = 0;
    if (!s_gslot || !s_gtmp) return;
    int n = stats_graph_build_page(w, &s_stats_view, s_gslot, s_gtmp);
    s_stats_slot_count = n;
    /* 2026-09-15(사용자 지시 — "기기명(Alias)이 길어지면 ...으로") — 2026-11-14 legend 한 줄에 선 수만큼 나눠 */
    int32_t each = (int32_t)(780 / (n > 0 ? n : 1)) - 30;
    for (int s = 0; s < n; s++) trim_to_width(s_gslot[s].label, ui_font_get(UI_FONT_SIZE_18), each);
}
/* 2026-09-10/11(재설계 — 라인그래프, 계열 4개 온도/습도/CO2/암모니아, 스케일별 사전집계
 * 저장에서 읽음, [[project_cntl_stats_graph_redesign_2026_09_10]]) — 계열마다 실제 단위/
 * 범위가 달라서 각 계열을 그 창 안의 최소~최대 기준 0~100으로 정규화.
 * 2026-09-15(재설계 — 그래프 결측/추세선 대화) — 값이 없는 슬롯도 이제 고정 점만 찍지
 * 않고 stats_graph_local_trend()로 추세선을 채워서 선이 끊기지 않게 함(사용자 지시:
 * "측정 주기가 길면... 선이 끊기고 점이 나오지" 문제 해결). 근처에 실측값이 너무 멀면
 * (STATS_GRAPH_LOW_SUPPORT_SLOTS 초과) 그 지점만 겹침 차트로 "저신뢰" 표시. 테이블 보고
 * 있을 때는 SD 조회 생략. 리턴값 false = SD 자체 오류(그 틱 중단)
 * 2026-09-15(그룹 재설계) — 계열은 이제 고정 chan_type이 아니라 s_stats_slot_*[]에서 읽음 */
static void stats_graph_update_controls(void);
static bool refresh_stats_graph(void)
{
    if (!s_stats_chart) return true;
    if (lv_obj_has_flag(s_stats_graph_view, LV_OBJ_FLAG_HIDDEN)) return true;

    /* 2026-09-11(사용자 지시 — 실측 137ms 안팎 확인 후 "갱신 주기는 15초로 결정") — 틱카운트
     * 나눗셈(2s 타이머라 5의 배수만 가능)으론 15000ms를 못 맞춰서 경과시간 직접 비교로 변경.
     * 스와이프/스케일변경 직후엔 force로 즉시 반영.
     * 2026-09-15(사용자 지적 — "60초(최단, 1H가 가장 짧은 주기니까) 이내는 갱신해봤자 아닌가?")
     * — 1H 스케일 버킷폭(60초)이 전체 스케일 중 가장 좁은 단위라, 그보다 자주 갱신해도
     * 대부분 같은 데이터를 다시 그리는 것뿐 — 15초는 "데이터가 실제로 바뀔 수 있는 최소
     * 간격"과 무관하게 정했던 값이라 60초로 늘림(불필요한 갱신 횟수 1/4로 감소) */
    /* 2026-09-30(사용자 지시 — 주기는 1분 고정, 매분 경계에 맞춤) — 60초 건너뛰기는 이제 통계 타이머 자체가
     * 매분 0초 직후에만 울리는 것으로 대신함(stats_page_timer_align_to_minute) */
    s_stats_graph_force_refresh = false;

    uint16_t idx = lv_dropdown_get_selected(s_stats_scale_dd);
    if (idx >= STATS_SCALE_COUNT) idx = 0;
    uint32_t scale_sec = STATS_SCALE_SECONDS[idx];
    uint32_t bucket_width = scale_sec / STATS_GRAPH_POINT_COUNT;
    if (bucket_width == 0) bucket_width = 1;

    uint32_t now = rtc_sync_get_unix_time();
    uint32_t offset_sec = (uint32_t)s_stats_graph_offset * scale_sec;
    uint32_t window_end   = (now > offset_sec) ? now - offset_sec : 0;
    uint32_t window_start = (window_end > scale_sec) ? window_end - scale_sec : 0;

    /* 2026-09-11(사용자 지시 — "데이터 읽기부터 그리기까지 소요 시간 측정해") — SD 읽기
     * 시작부터 차트에 값 세팅 끝까지(실제 픽셀 드로잉은 이후 LVGL 자체 렌더 패스에서 별도로
     * 일어남 — 그건 이 함수 범위 밖이라 여기 포함 안 됨) */
    int64_t t_start_us = esp_timer_get_time();

    /* 2026-09-15(사용자 지시 — "SD 읽기, 회귀 계산, 그리기 완료 이 3가지로 나누어 로그로
     * 측정해") — 1/3: SD 읽기만 따로 측정(회귀 실측은 아래 계열별 루프에 이미 있음,
     * 그리기 완료는 함수 끝의 LV_EVENT_REFR_READY 훅에서 별도로 로그)
     * 2026-09-15(그룹 재설계) — chan_type뿐 아니라 mac까지 슬롯별로 다름(s_stats_slot_*) */
    int64_t t_sdread_start_us = esp_timer_get_time();
    /* 2026-09-28 — 이 스케일의 창에 저장된 칸을 한 번 읽고, 그 안의 계열로 슬롯을 만듦(PSRAM 창 버퍼, 1회 할당) */
    static stats_window_t *s_graph_win = NULL;
    if (!s_graph_win) s_graph_win = stats_window_alloc();
    if (!s_graph_win) return true;
    /* 2026-10-03 — 슬롯 계산 결과(PSRAM, LVGL 태스크 전용). 2026-11-14 — 같은 단위끼리 축을 합치려고 슬롯 전부를 먼저 계산 */
    static ui_stats_series_t *s_graph_ser = NULL;
    if (!s_graph_ser) s_graph_ser = heap_caps_calloc(STATS_GRAPH_SERIES_COUNT, sizeof(*s_graph_ser), MALLOC_CAP_SPIRAM);
    if (!s_graph_ser) return true;
    if (!stats_window_load(s_graph_win, (uint8_t)idx, window_start, window_end)) return false;  /* SD 자체 문제 — 즉시 중단 */
    stats_graph_build_slots(s_graph_win);
    stats_graph_update_controls();   /* 2026-11-14 — 1단 단추(있는 묶음·보드에 맞춰) */
    int64_t t_sdread_end_us = esp_timer_get_time();
    ESP_LOGD(TAG, "STATSGRAPH SD read (%u buckets, %d series, %d slots, scaleidx=%u): %lldus",
             (unsigned)s_graph_win->nb, s_graph_win->ns, s_stats_slot_count,
             (unsigned)idx, (long long)(t_sdread_end_us - t_sdread_start_us));

    lv_chart_set_point_count(s_stats_chart, STATS_GRAPH_POINT_COUNT);
    lv_chart_set_point_count(s_stats_gap_chart, STATS_GRAPH_POINT_COUNT);
    s_stats_chart_shown_points = STATS_GRAPH_POINT_COUNT;
    /* 2026-10-28 — 정규화 0~NORM_MAX가 차트 위아래 끝에서 STATS_GRAPH_EDGE_PX씩 떨어지게 축을 늘림(차트 높이로 계산, 두 차트 같게) */
    {
        lv_obj_update_layout(s_stats_chart);   /* 처음 열 때는 아직 배치 전이라 높이가 0일 수 있음 */
        int32_t ch = lv_obj_get_content_height(s_stats_chart);
        s_stats_axis_margin = (ch > 2 * STATS_GRAPH_EDGE_PX)
            ? (STATS_GRAPH_EDGE_PX * STATS_GRAPH_NORM_MAX + (ch - 2 * STATS_GRAPH_EDGE_PX) / 2) / (ch - 2 * STATS_GRAPH_EDGE_PX) : 0;
        lv_chart_set_axis_range(s_stats_chart, LV_CHART_AXIS_PRIMARY_Y, -s_stats_axis_margin, STATS_GRAPH_NORM_MAX + s_stats_axis_margin);
        lv_chart_set_axis_range(s_stats_gap_chart, LV_CHART_AXIS_PRIMARY_Y, -s_stats_axis_margin, STATS_GRAPH_NORM_MAX + s_stats_axis_margin);
    }

    /* 지금 그룹의 슬롯 수보다 많이 켜져 있던 이전 그룹의 계열(예: Agar 4개 -> 가스 2개로
     * 전환)은 숨기고 값도 비워서, 다음 탭 조회 등에서 stale 데이터가 안 잡히게 함 */
    for (int s = s_stats_slot_count; s < STATS_GRAPH_SERIES_COUNT; s++) {
        lv_obj_add_flag(s_stats_leg_item[s], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_stats_graph_max_label[s], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_stats_graph_min_label[s], LV_OBJ_FLAG_HIDDEN);
        for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) s_stats_chart_has_value[s][i] = false;
        lv_chart_set_all_value(s_stats_chart, s_stats_chart_series[s], LV_CHART_POINT_NONE);
        lv_chart_set_all_value(s_stats_gap_chart, s_stats_gap_series[s], LV_CHART_POINT_NONE);
    }

    /* 2026-09-15 — 회귀 계산 구간만 따로 실측(사용자 요청: "연산 속도가 얼마나 걸릴 지도 모르겠고").
     * 2026-10-03 — 칸 값·최소/최대·추세·저신뢰는 웹과 같이 쓰는 stats_graph_series_compute()로.
     * 2026-11-14 — 슬롯 전부를 먼저 계산하고 같은 단위끼리 축을 합침(웹과 같은 stats_graph_unify_axes) */
    int64_t t_regr_all_us = esp_timer_get_time();
    {
        ui_stats_series_t *dp[STATS_GRAPH_SERIES_COUNT];
        for (int s = 0; s < s_stats_slot_count; s++) dp[s] = &s_graph_ser[s];
        stats_graph_compute_page(s_graph_win, s_gslot, s_stats_slot_count, dp);
    }
    ESP_LOGD(TAG, "STATSGRAPH compute (%d slots): %lldus", s_stats_slot_count, (long long)(esp_timer_get_time() - t_regr_all_us));

    for (int s = 0; s < s_stats_slot_count; s++) {
        lv_obj_remove_flag(s_stats_leg_item[s], LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(s_stats_leg_lbl[s], s_gslot[s].label);
        if (s_stats_applied_rgb[s] != s_gslot[s].rgb) {   /* 2026-11-14 — 색은 보기·선 종류로(바뀔 때만) */
            lv_color_t c = lv_color_hex(s_gslot[s].rgb);
            lv_chart_set_series_color(s_stats_chart, s_stats_chart_series[s], c);
            lv_chart_set_series_color(s_stats_gap_chart, s_stats_gap_series[s], c);
            lv_obj_set_style_bg_color(s_stats_leg_sw[s], c, 0);
            s_stats_applied_rgb[s] = s_gslot[s].rgb;
        }

        int64_t t_regr_start_us = esp_timer_get_time();
        const ui_stats_series_t *d = &s_graph_ser[s];
        bool have_range = d->have_range;
        float mn = d->mn, mx = d->mx;
        float span = (have_range && mx > mn) ? (mx - mn) : 0.0f;

        int32_t norm_vals[STATS_GRAPH_POINT_COUNT];
        int32_t gap_vals[STATS_GRAPH_POINT_COUNT];
        int32_t slot_norm[STATS_GRAPH_POINT_COUNT];

        /* 1차 패스 — 탭 표시용 실측값과 추세값의 정규화(0~STATS_GRAPH_NORM_MAX) */
        for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) {
            s_stats_chart_has_value[s][i] = d->has[i];  /* 탭-값 표시는 실측일 때만(추세값 아님) */
            if (d->has[i]) s_stats_chart_real_values[s][i] = d->vals[i];
            if (d->trend_has[i]) {
                int32_t n = (span > 0.0f) ? (int32_t)(((d->trend[i] - mn) / span) * STATS_GRAPH_NORM_MAX + 0.5f) : STATS_GRAPH_NORM_MAX / 2;
                if (n < 0) n = 0;
                if (n > STATS_GRAPH_NORM_MAX) n = STATS_GRAPH_NORM_MAX;
                slot_norm[i] = n;
            }
        }

        /* 2026-09-15(사용자 지적 — "실선와 점선이 함께 나와... 내가 의도한 건 점을 찍는 게
         * 아니고 선의 스타일이 점으로 바뀌는 건데") — 2차 패스: 한 슬롯이 실선/점선 두 시리즈에
         * 동시에 값을 갖지 않도록 상호배타적으로 배정(그래야 겹쳐 보이는 버그가 없음). 단,
         * 저신뢰 구간과 맞닿는 "경계"의 확신 슬롯 하나는 양쪽 시리즈에 다 넣어서 실선<->점선이
         * 끊김 없이 이어붙게 함 */
        for (uint32_t i = 0; i < STATS_GRAPH_POINT_COUNT; i++) {
            if (!d->trend_has[i]) {
                /* 이 창에 실측값이 하나도 없음 — 창 평균조차 없으니 옛 계열별 고정높이로 폴백 */
                norm_vals[i] = LV_CHART_POINT_NONE;
                gap_vals[i] = s_stats_gap_ref_height[s];
                continue;
            }
            /* 2026-11-14 — 평균선의 일부 센싱이 빠진 칸(part)도 점선(사용자 결정) */
            bool low_i = d->low[i] || d->part[i];
            bool neighbor_low = (i > 0 && (d->low[i - 1] || d->part[i - 1]) && d->trend_has[i - 1]) ||
                                 (i + 1 < STATS_GRAPH_POINT_COUNT && (d->low[i + 1] || d->part[i + 1]) && d->trend_has[i + 1]);
            bool on_dashed = low_i || neighbor_low;
            bool on_solid  = !low_i;
            norm_vals[i] = on_solid  ? slot_norm[i] : LV_CHART_POINT_NONE;
            gap_vals[i]  = on_dashed ? slot_norm[i] : LV_CHART_POINT_NONE;
        }
        int64_t t_regr_end_us = esp_timer_get_time();
        ESP_LOGD(TAG, "STATSGRAPH regression (%d series, %d slots): %lldus", s, STATS_GRAPH_POINT_COUNT,
                 (long long)(t_regr_end_us - t_regr_start_us));

        lv_chart_set_series_values(s_stats_chart, s_stats_chart_series[s], norm_vals, STATS_GRAPH_POINT_COUNT);
        /* 점선 차트는 칸 값만 들고, 그리기는 cb_stats_gap_draw가 선을 따라 직접 */
        lv_chart_set_series_values(s_stats_gap_chart, s_stats_gap_series[s], gap_vals, STATS_GRAPH_POINT_COUNT);

        /* 2026-09-11(사용자 지적 — "상단에 4계열 최대값, 하단에 4계열 최소값") — 정규화상
         * NORM_MAX=그 계열의 축 위, 0=축 아래라서 차트 맨 위/맨 아래와 항상 일치함(10-28부터 축은 최소 폭까지 넓힌 값) */
        /* 2026-11-14 — 같은 단위는 축이 하나라 최대·최소 글씨도 하나(그 단위의 첫 선에만). 선이 여럿인 단위는 어느 선의 색도 아니라
         * 짙은 회색 */
        int lead = s, same = 0;
        for (int q = 0; q < s_stats_slot_count; q++) {
            if (s_gslot[q].chan != s_gslot[s].chan) continue;
            if (q < lead) lead = q;
            same++;
        }
        bool show = lead == s && have_range;
        lv_color_t lc = same > 1 ? lv_palette_darken(LV_PALETTE_GREY, 3) : lv_color_hex(s_gslot[s].rgb);
        lv_obj_set_style_text_color(s_stats_graph_max_label[s], lc, 0);
        lv_obj_set_style_text_color(s_stats_graph_min_label[s], lc, 0);
        ui_str_id_t label_id, unit_id;
        chan_type_to_strs(s_gslot[s].chan, &label_id, &unit_id);
        (void)label_id;
        char numbuf[24];
        if (s_stats_graph_max_label[s]) {
            if (show) {
                stats_graph_format_axis(mx, d->dec, ui_str(unit_id), numbuf, sizeof(numbuf));
                lv_label_set_text(s_stats_graph_max_label[s], numbuf);
                lv_obj_remove_flag(s_stats_graph_max_label[s], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(s_stats_graph_max_label[s], LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (s_stats_graph_min_label[s]) {
            if (show) {
                stats_graph_format_axis(mn, d->dec, ui_str(unit_id), numbuf, sizeof(numbuf));
                lv_label_set_text(s_stats_graph_min_label[s], numbuf);
                lv_obj_remove_flag(s_stats_graph_min_label[s], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(s_stats_graph_min_label[s], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    refresh_stats_graph_x_labels(idx, offset_sec);

    /* 2026-09-15 — 차트 데이터 세팅이 끝난 지금 시점을 "그리기 요청 시각"으로 찍음. 실제
     * 완료는 cb_stats_draw_refr_ready()가 다음 LV_EVENT_REFR_READY에서 로그 */
    s_stats_draw_request_us = esp_timer_get_time();
    s_stats_draw_pending = true;

    int64_t t_end_us = esp_timer_get_time();
    ESP_LOGD(TAG, "MEMDIAG graph window refresh (read..chart data): %lld us (scaleidx=%u)",
             (long long)(t_end_us - t_start_us), (unsigned)idx);
    return true;
}

/* 2026-11-14(사용자 설계 — 그래프 보기) — 1단 단추: 보일지·글씨·고름(파랑)/안 고름(회색) */
/* 2026-11-14(사용자 결정 — 단계마다 고른 색: 파랑 -> 진한 주황 -> 보라) */
static lv_color_t stats_level_color(int level)
{
    if (level == 0) return lv_palette_main(LV_PALETTE_BLUE);
    if (level == 1) return lv_palette_darken(LV_PALETTE_ORANGE, 3);
    return lv_palette_main(LV_PALETTE_PURPLE);
}

static void stats_btn_set(lv_obj_t *b, bool show, bool on, const char *text, int level)
{
    if (!b) return;
    if (!show) { lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN); return; }
    lv_obj_remove_flag(b, LV_OBJ_FLAG_HIDDEN);
    lv_obj_t *l = lv_obj_get_child(b, 0);
    if (l) lv_label_set_text(l, text);
    lv_obj_set_style_bg_color(b, on ? stats_level_color(level) : lv_palette_main(LV_PALETTE_GREY), 0);
}

/* 1단: [T/H][Gas][Basic](있는 것만), T/H면 [Kind][Device], 그 옆에 [AirT][AirH][AgarT] 또는 보드 별명 */
static void stats_graph_update_controls(void)
{
    static const ui_str_id_t s_cat[STATS_CAT_COUNT] = { STR_GRAPH_CAT_TH, STR_VIEW_GROUP_GAS, STR_PRECISION_BASIC };
    static const ui_str_id_t s_mode[STATS_TH_MODE_COUNT] = { STR_GRAPH_KIND, STR_GRAPH_DEVICE };
    static const ui_str_id_t s_kind[STATS_KIND_COUNT] = { STR_GRAPH_AIRT, STR_GRAPH_AIRH, STR_GRAPH_AGART };
    for (int c = 0; c < STATS_CAT_COUNT; c++) stats_btn_set(s_stats_cat_btn[c], s_stats_view.cat_has[c], c == s_stats_view.cat, ui_str(s_cat[c]), 0);
    bool th = s_stats_view.cat == STATS_CAT_TH && s_stats_view.cat_has[STATS_CAT_TH];
    for (int m = 0; m < STATS_TH_MODE_COUNT; m++) stats_btn_set(s_stats_mode_btn[m], th, m == s_stats_view.mode, ui_str(s_mode[m]), 1);
    for (int i = 0; i < STATS_PAGE_BTNS; i++) {
        if (th && s_stats_view.mode == STATS_TH_KIND && i < STATS_KIND_COUNT) {
            stats_btn_set(s_stats_page_btn[i], true, i == s_stats_view.kind, ui_str(s_kind[i]), 2);
        } else if (th && s_stats_view.mode == STATS_TH_DEVICE && i < s_stats_view.dev_count) {
            char bl[40];
            board_label(s_stats_view.dev_list[i], bl, sizeof(bl));
            trim_to_width(bl, ui_font_get(UI_FONT_SIZE_18), 90);
            stats_btn_set(s_stats_page_btn[i], true, s_stats_view.dev_chosen && memcmp(s_stats_view.dev_list[i], s_stats_view.dev_mac, 6) == 0, bl, 2);
        } else {
            stats_btn_set(s_stats_page_btn[i], false, false, "", 2);
        }
    }
    /* 단추가 다 숨은 단계는 덩어리째 숨김(줄 간격이 남지 않게) */
    for (int g = 1; g < 3; g++) {
        if (!s_stats_seg[g]) continue;
        if (th) lv_obj_remove_flag(s_stats_seg[g], LV_OBJ_FLAG_HIDDEN);
        else    lv_obj_add_flag(s_stats_seg[g], LV_OBJ_FLAG_HIDDEN);
    }
}

/* 보기가 바뀜 — 탭 값 박스는 닫고 바로 다시 그림 */
static void stats_graph_view_changed(void)
{
    if (s_stats_chart_tap_label) {
        lv_obj_add_flag(s_stats_chart_tap_label, LV_OBJ_FLAG_HIDDEN);
        s_stats_chart_tap_shown_series = -1;
    }
    s_stats_graph_force_refresh = true;
    refresh_stats_graph();
}

static void cb_stats_cat_tap(lv_event_t *e)
{
    s_stats_view.cat = (uint8_t)(intptr_t)lv_event_get_user_data(e);
    stats_graph_view_changed();
}

static void cb_stats_mode_tap(lv_event_t *e)
{
    s_stats_view.mode = (uint8_t)(intptr_t)lv_event_get_user_data(e);
    stats_graph_view_changed();
}

static void cb_stats_page_tap(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_stats_view.mode == STATS_TH_KIND) {
        if (i < STATS_KIND_COUNT) s_stats_view.kind = (uint8_t)i;
    } else if (i < s_stats_view.dev_count) {
        memcpy(s_stats_view.dev_mac, s_stats_view.dev_list[i], 6);
        s_stats_view.dev_chosen = true;
    }
    stats_graph_view_changed();
}

/* 2026-09-10(사용자 지시 — "탭하면 값이 나타나는 것") — 탭 x좌표로 가장 가까운 인덱스를
 * 찾고(보이는 계열 중 하나 기준, x좌표는 계열 무관하게 공통), 그 인덱스에서 탭 y좌표와
 * 가장 가까운 보이는 계열 하나를 골라 실제 값을 표시(사용자 지시: "가장 가까운 점") */
static void cb_stats_chart_tap(lv_event_t *e)
{
    (void)e;
    if (!s_stats_chart_tap_label) return;
    lv_indev_t *indev = lv_indev_active();
    if (!indev) return;
    lv_point_t p;
    lv_indev_get_point(indev, &p);

    uint32_t point_count = s_stats_chart_shown_points;
    if (point_count == 0) return;

    int ref_series = -1;
    for (int s = 0; s < s_stats_slot_count; s++) {
        ref_series = s; break;   /* 2026-11-14 — 켜고 끄기 없음(legend) — 첫 선 */
    }
    if (ref_series < 0) return;

    lv_area_t chart_coords;
    lv_obj_get_coords(s_stats_chart, &chart_coords);

    /* 2026-11-15(사용자 지적 — CO2만 탭이 안 됨) — 측정 간격이 칸보다 길면(CO2 10분, 1시간 창 1분 칸) 실측 칸이 드묾.
     * 가장 가까운 칸이 아니라 실측값이 있는 칸 중 가장 가까운 칸을 고름(너무 멀면 표시 안 함) */
    uint32_t nearest_idx = 0;
    int32_t best_dist = INT32_MAX;
    for (uint32_t i = 0; i < point_count; i++) {
        bool any = false;
        for (int s = 0; s < s_stats_slot_count && !any; s++) any = s_stats_chart_has_value[s][i];
        if (!any) continue;
        lv_point_t pp;
        lv_chart_get_point_pos_by_id(s_stats_chart, s_stats_chart_series[ref_series], i, &pp);
        int32_t px = chart_coords.x1 + pp.x;
        int32_t dist = (p.x > px) ? (p.x - px) : (px - p.x);
        if (dist < best_dist) { best_dist = dist; nearest_idx = i; }
    }
    if (best_dist > STATS_TAP_MAX_DX) return;

    int chosen_series = -1;
    int32_t best_y_dist = INT32_MAX;
    for (int s = 0; s < s_stats_slot_count; s++) {
        if (!s_stats_chart_has_value[s][nearest_idx]) continue;
        lv_point_t pp;
        lv_chart_get_point_pos_by_id(s_stats_chart, s_stats_chart_series[s], nearest_idx, &pp);
        int32_t py = chart_coords.y1 + pp.y;
        int32_t dist = (p.y > py) ? (p.y - py) : (py - p.y);
        if (dist < best_y_dist) { best_y_dist = dist; chosen_series = s; }
    }
    if (chosen_series < 0) return;
    float v = s_stats_chart_real_values[chosen_series][nearest_idx];

    ui_str_id_t label_id, unit_id;
    if (!chan_type_to_strs(s_gslot[chosen_series].chan, &label_id, &unit_id)) return;
    int scaled = (int)(v * 100.0f + 0.5f);
    char buf[64];
    snprintf(buf, sizeof(buf), "%s: %d.%02d%s", ui_str(label_id), scaled / 100, scaled % 100, ui_str(unit_id));
    lv_label_set_text(s_stats_chart_tap_label, buf);

    /* 2026-09-12(원 설계 carried-forward — "탭 위치에 직접 그려") — 고른 계열/지점의 실제
     * 화면좌표에 박스를 놓음(다음 렌더에 라벨 크기가 반영되므로, 폭을 넘어가지 않게 clamp) */
    lv_point_t chosen_pp;
    lv_chart_get_point_pos_by_id(s_stats_chart, s_stats_chart_series[chosen_series], nearest_idx, &chosen_pp);
    lv_obj_update_layout(s_stats_chart_tap_label);
    int32_t lbl_w = lv_obj_get_width(s_stats_chart_tap_label);
    int32_t lbl_h = lv_obj_get_height(s_stats_chart_tap_label);
    int32_t chart_w = lv_obj_get_width(s_stats_chart);
    int32_t chart_h = lv_obj_get_height(s_stats_chart);
    int32_t x = chosen_pp.x - lbl_w / 2;
    int32_t y = chosen_pp.y - lbl_h - 6;  /* 점 바로 위 */
    if (x < 0) x = 0;
    if (x + lbl_w > chart_w) x = chart_w - lbl_w;
    if (y < 0) y = chosen_pp.y + 6;  /* 위 공간이 없으면 점 아래로 */
    if (y + lbl_h > chart_h) y = chart_h - lbl_h;
    lv_obj_set_pos(s_stats_chart_tap_label, x, y);
    lv_obj_remove_flag(s_stats_chart_tap_label, LV_OBJ_FLAG_HIDDEN);
    s_stats_chart_tap_shown_series = chosen_series;
}

/* 2026-09-10(재설계 — SD I/O를 stats_io_worker_task로 격리) — 이 타이머는 이제 SD를 전혀
 * 안 건드림(순수 렌더). 예전엔 여기서 SD fopen/fread/fclose가 직접 일어나서 SD 장애 시
 * 몇 초씩 LVGL 태스크를 막아 태스크워치독까지 발동시켰음
 * ([[feedback_design_for_exceptions_not_just_fails]]) — 그 SD 접근은 전부 워커로 옮기고,
 * 여기는 워커가 미리 계산해둔 스냅샷을 읽어 화면만 그림. 타이밍 로그는 "렌더가 실제로
 * 빨라졌는지"를 원복 전/후 비교할 수 있게 그대로 유지 */
/* 2026-09-30(사용자 지시 — "2초는 너무 빠르다... 주기는 그냥 1분으로 고정", 측정값이 없어도 없음 점을 그려야 해서
 * 타이머는 유지) — 통계 타이머가 다음 분 0초 직후(+500ms)에 울리게 맞춤. 가장 짧은 그래프 점 간격(1H 스케일)이
 * 1분이라 그 사이엔 그림이 바뀌지 않음. 측정값은 올 때마다 바로 기록되므로 경계 직후면 끝난 1분이 다 반영돼 있음 */
static void stats_page_timer_align_to_minute(void)
{
    if (!s_stats_page_timer) return;
    uint32_t now = rtc_sync_get_unix_time();
    uint32_t delay_ms = now ? (60 - now % 60) * 1000 + 500 : 60000;
    lv_timer_set_period(s_stats_page_timer, delay_ms);
    lv_timer_reset(s_stats_page_timer);
}

static void refresh_stats_page(lv_timer_t *t)
{
    (void)t;
    stats_page_timer_align_to_minute();
    stats_store_flush_ended_buckets(rtc_sync_get_unix_time());  /* 방금 끝난 칸까지 파일에 쓴 뒤 그림 */
    /* 2026-09-15(사용자 설계) — 표가 별도 Record 팝업으로 분리되면서 refresh_stats_table()
     * 호출 제거(그 팝업 자체 생명주기/네비게이션 콜백이 직접 부름, 새 측정값이 기록될 때는
     * on_stats_appended()가 부름) */
    size_t before = MEMDIAG_HEAP();
    uint32_t t0 = lv_tick_get();
    bool ok = refresh_stats_overview_panel();
    uint32_t t1 = lv_tick_get();
    if (ok) ok = refresh_stats_graph();
    uint32_t t3 = lv_tick_get();
    if (!ok) report_sd_io_fail("stats tab query");
    if ((t3 - t0) > 50) {  /* 50ms 이상 걸린 사이클만 로그(매번 찍으면 스팸) */
        ESP_LOGD(TAG, "MEMDIAG refresh_stats_page timing: overview=%ums graph=%ums total=%ums",
                 (unsigned)(t1 - t0), (unsigned)(t3 - t1), (unsigned)(t3 - t0));
    }
    size_t after = MEMDIAG_HEAP();
    if (before != after) {
        ESP_LOGD(TAG, "MEMDIAG refresh_stats_page: internal %u -> %u (delta=%d)",
                 (unsigned)before, (unsigned)after, (int)before - (int)after);
    }
}

/* 2026-09-30(사용자 지시 — "새 측정값이 올 때 갱신해야지") — 새 측정값이 SD에 기록되면 Record 표를 다시 채움.
 * 09-15에 표를 Record 팝업으로 나누면서 갱신이 빠졌던 것. 이전 페이지를 보는 중엔 그대로 둠 */
static void cb_async_stats_appended(void *arg)
{
    (void)arg;
    if (!s_stats_table || s_stats_page_index != 0) return;
    if (!refresh_stats_table()) report_sd_io_fail("record table");
}

static void on_stats_appended(void)  /* 기록 태스크(stats_wr)에서 불림 — 2026-10-09 ui_post로 */
{
    ui_post(cb_async_stats_appended, NULL);
}

static void stats_prev_page_cb(lv_event_t *e)
{
    (void)e;
    uint32_t total = stats_store_get_count();
    uint32_t total_pages = (total + STATS_STORE_PAGE_SIZE - 1) / STATS_STORE_PAGE_SIZE;
    if (total_pages == 0) total_pages = 1;
    if (s_stats_page_index + 1 < total_pages) s_stats_page_index++;
    refresh_stats_table();
}

static void stats_next_page_cb(lv_event_t *e)
{
    (void)e;
    if (s_stats_page_index > 0) s_stats_page_index--;
    refresh_stats_table();
}

/* 2026-09-07(사용자 지시 — "10개씩 이동 단추도 있으면") — 1칸 이동과 동일 원칙, 그냥
 * STATS_JUMP_PAGE_COUNT칸씩 클램프 */
static void stats_jump_prev_page_cb(lv_event_t *e)
{
    (void)e;
    uint32_t total = stats_store_get_count();
    uint32_t total_pages = (total + STATS_STORE_PAGE_SIZE - 1) / STATS_STORE_PAGE_SIZE;
    if (total_pages == 0) total_pages = 1;
    s_stats_page_index += STATS_JUMP_PAGE_COUNT;
    if (s_stats_page_index + 1 > total_pages) s_stats_page_index = total_pages - 1;
    refresh_stats_table();
}

static void stats_jump_next_page_cb(lv_event_t *e)
{
    (void)e;
    s_stats_page_index = (s_stats_page_index > STATS_JUMP_PAGE_COUNT) ? s_stats_page_index - STATS_JUMP_PAGE_COUNT : 0;
    refresh_stats_table();
}

/* 2026-09-07(사용자 지시 — "저장값 지우기 기능도", "지울때 확인 팝업도") — Yes/Cancel
 * 공용 확인팝업(show_confirm_popup) 재사용 */
static void cb_delete_stats_confirmed(void *ctx)
{
    (void)ctx;
    stats_store_delete_all();
    s_stats_page_index = 0;
    refresh_stats_table();
    refresh_stats_overview_panel();
}

static void cb_delete_stats_tap(lv_event_t *e)
{
    (void)e;
    show_confirm_popup(ui_str(STR_CONFIRM_DELETE_STATS), MODAL_KIND_WARNING, cb_delete_stats_confirmed, NULL);
}

/* 2026-09-15(사용자 설계 — "지금의 테이블과 그래프 오가는 걸 없애고") — 표<->그래프 전환
 * 자체가 없어짐(표는 별도 Record 팝업). switch_to_graph_view/switch_to_table_view/
 * cb_switch_to_graph_tap/cb_switch_to_table_tap 삭제. 세로 스와이프(페이지 이동)만 남김 */
static void cb_stats_table_gesture(lv_event_t *e)
{
    (void)e;
    lv_indev_t *indev = lv_indev_active();
    if (!indev) return;
    lv_dir_t dir = lv_indev_get_gesture_dir(indev);
    if (dir == LV_DIR_TOP)    { stats_next_page_cb(NULL); return; }  /* 위로 스와이프 = 다음(최신) */
    if (dir == LV_DIR_BOTTOM) { stats_prev_page_cb(NULL); return; }  /* 아래로 스와이프 = 이전(과거) */
}

/* 2026-09-11(그래프 재설계 항목4, 사용자 확정 — "테이블 그래프 스와이프 안쓰는데?") — 기존
 * 좌우 스와이프로 테이블<->그래프 전환하던 건 실사용 안 하는 걸로 확인돼서, 좌우는 원래
 * 설계대로 시간 이동에 씀(테이블<->그래프 전환은 "<<"/">>" 버튼으로만). 왼쪽 스와이프=더
 * 과거로(오프셋 증가), 오른쪽 스와이프=더 최근으로(오프셋 감소, 0 미만/미래 없음) */
/* 2026-09-11(사용자 지시 — "기기 반응이 느린 편... 스와이프 인식됨을 알려야") — 힌트를
 * 보여준 프레임이 실제로 화면에 그려질 기회를 주기 위해, 무거운 작업(SD 재조회+다시
 * 그리기)은 이 프레임 안에서 동기 실행하지 않고 lv_async_call로 다음 루프로 미룸
 * (event-driven 패턴, [[feedback_event_driven_not_polling]]) */
static void stats_graph_swipe_async_refresh(void *user_data)
{
    (void)user_data;
    s_stats_graph_force_refresh = true;
    refresh_stats_graph();
    if (s_stats_graph_swipe_hint) lv_obj_add_flag(s_stats_graph_swipe_hint, LV_OBJ_FLAG_HIDDEN);
}

/* older=true: 과거로(offset++, "<<"), older=false: 현재쪽으로(offset--, ">>", 0에서 멈춤) */
static void stats_graph_pan(bool older)
{
    if (older) {
        s_stats_graph_offset++;
    } else {
        if (s_stats_graph_offset == 0) return;
        s_stats_graph_offset--;
    }
    if (s_stats_graph_swipe_hint) {
        lv_label_set_text(s_stats_graph_swipe_hint, older ? "<<" : ">>");
        lv_obj_remove_flag(s_stats_graph_swipe_hint, LV_OBJ_FLAG_HIDDEN);
    }
    lv_async_call(stats_graph_swipe_async_refresh, NULL);
}

static void cb_stats_graph_pan_left_tap(lv_event_t *e)
{
    (void)e;
    stats_graph_pan(true);
}

static void cb_stats_graph_pan_right_tap(lv_event_t *e)
{
    (void)e;
    stats_graph_pan(false);
}

/* 2026-09-04(사용자 지시 — 요약판넬 우측에 신호세기, 숫자보다 막대/흔한 와이파이 표시형태로,
 * 이후 "5개로 해") — 높이가 다른 막대 5개, RSSI 임계값에 따라 왼쪽부터 채움(폰 상태바와
 * 동일한 관례) */
#define SIGNAL_BAR_COUNT 5

static lv_obj_t *create_signal_widget(lv_obj_t *parent)
{
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_set_size(box, 28, 16);
    lv_obj_set_style_bg_opa(box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(box, 0, 0);
    lv_obj_set_style_pad_all(box, 0, 0);
    lv_obj_set_style_pad_column(box, 1, 0);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(box, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    lv_obj_clear_flag(box, LV_OBJ_FLAG_SCROLLABLE);

    static const uint8_t bar_h[SIGNAL_BAR_COUNT] = { 4, 7, 10, 13, 16 };
    for (int i = 0; i < SIGNAL_BAR_COUNT; i++) {
        lv_obj_t *bar = lv_obj_create(box);
        lv_obj_set_size(bar, 3, bar_h[i]);
        lv_obj_set_style_radius(bar, 0, 0);
        lv_obj_set_style_border_width(bar, 0, 0);
        lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(bar, lv_palette_main(LV_PALETTE_GREY), 0);
        lv_obj_clear_flag(bar, LV_OBJ_FLAG_SCROLLABLE);
    }
    return box;
}

/* 2026-09-15(사용자 지시 — "wifi 아이콘 색을 바꿀 수 있으면, Active도 없앨 수 있겠네.
 * Active는 지금처럼 파랑, 그 외는 빨강") — 채워진 막대 색으로 Active/Paired 텍스트를
 * 대체함(is_active 인자 추가). 카메라 행은 기존 동작 유지(항상 파랑, true로 호출) */
/* 2026-09-15(사용자 정정 — "파랑(액티브)-통신 중, 녹색(페어드)-자는 중, 빨강(문제)-오르판
 * 가기 전 상태") — Active=파랑, Paired(정상 대기/딥슬립)=녹색, near_orphan(고아 타임아웃에
 * 근접)=빨강. near_orphan은 호출부가 last_seen_ms/node_hub_node_timeout_ms()로 계산 */
static void update_signal_widget(lv_obj_t *box, bool has_rssi, int8_t rssi, bool is_active, bool near_orphan)
{
    int filled;
    if      (!has_rssi)   filled = 0;
    else if (rssi >= -45) filled = 5;
    else if (rssi >= -55) filled = 4;
    else if (rssi >= -65) filled = 3;
    else if (rssi >= -75) filled = 2;
    else if (rssi >= -85) filled = 1;
    else                  filled = 0;

    lv_color_t filled_color;
    if (near_orphan) filled_color = lv_palette_main(LV_PALETTE_RED);
    else if (is_active) filled_color = lv_palette_main(LV_PALETTE_BLUE);
    else filled_color = lv_palette_main(LV_PALETTE_GREEN);
    for (int i = 0; i < SIGNAL_BAR_COUNT; i++) {
        lv_obj_t *bar = lv_obj_get_child(box, i);
        lv_obj_set_style_bg_color(bar, (i < filled) ? filled_color
                                                     : lv_palette_main(LV_PALETTE_GREY), 0);
    }
}

/* 2026-09-16(SR/Power Control) — 고정 2행 텍스트/색만 갱신(구조 재구성 없음, 페어링 목록이
 * 아니라서 Sensor/Camera처럼 dash_changed 재빌드가 필요 없음) */
/* 2026-10-03 — 릴레이 요약 문장 틀 채우기: {act} {item} {dir} {value}. 웹 SPA도 같은 틀을 같은 규칙으로 채움 */
static void fill_relay_summary(char *out, size_t cap, const char *act, const char *item, const char *dir, const char *value)
{
    const char *t = ui_str(STR_FMT_RELAY_SUMMARY);
    size_t n = 0;
    out[0] = '\0';
    while (*t && n + 1 < cap) {
        const char *rep = NULL;
        size_t skip = 0;
        if (strncmp(t, "{act}", 5) == 0) { rep = act; skip = 5; }
        else if (strncmp(t, "{item}", 6) == 0) { rep = item; skip = 6; }
        else if (strncmp(t, "{dir}", 5) == 0) { rep = dir; skip = 5; }
        else if (strncmp(t, "{value}", 7) == 0) { rep = value; skip = 7; }
        if (rep) {
            int w = snprintf(out + n, cap - n, "%s", rep);
            if (w < 0) break;
            n += (size_t)w;
            if (n >= cap) { n = cap - 1; break; }
            t += skip;
        } else {
            out[n++] = *t++;
        }
    }
    out[n] = '\0';
}

/* 2026-11-12 — 방식 이름(STR_OPT_RELAY_MODE_LIST의 mode번째 줄) */
static void relay_mode_name(int mode, char *out, size_t cap)
{
    const char *p = ui_str(STR_OPT_RELAY_MODE_LIST);
    for (int k = 0; k < mode && p; k++) {
        p = strchr(p, '\n');
        if (p) p++;
    }
    if (!p) { out[0] = '\0'; return; }
    const char *e = strchr(p, '\n');
    snprintf(out, cap, "%.*s", e ? (int)(e - p) : (int)strlen(p), p);
}

/* 강제가 풀리면 돌아갈 방식(상태) */
static int relay_return_mode(int i)
{
    const power_relay_config_t *cfg = power_relay_get_config(i);
    const power_relay_timer_t *t = power_relay_get_timer(i);
    if (!cfg || !cfg->active) return RELAY_MODE_UNSET;
    if (t && t->timer_mode) return RELAY_MODE_TIMER;
    return cfg->ai_mode ? RELAY_MODE_SENSOR_AI : RELAY_MODE_SENSOR_MANUAL;
}

/* 2026-11-18(사용자 결정) — 대기 중인 원격 기기 줄(센스 대기 줄과 같은 글·같은 연결 확인창). 원격 줄이나 대기 기기가 있으면 true */
static bool refresh_power_wait_list(void)
{
    if (!s_power_wait_list) return false;
    if (!s_power_wait_nodes) s_power_wait_nodes = heap_caps_calloc(NODE_HUB_MAX_NODES, sizeof(node_hub_node_t), MALLOC_CAP_SPIRAM);
    if (!s_power_wait_tmp) s_power_wait_tmp = heap_caps_calloc(NODE_HUB_MAX_NODES, sizeof(node_hub_node_t), MALLOC_CAP_SPIRAM);
    if (!s_power_wait_nodes || !s_power_wait_tmp) return false;
    int total = node_hub_get_nodes(HUB_NODE_KIND_BORIL, s_power_wait_tmp, NODE_HUB_MAX_NODES);
    int count = 0;
    for (int i = 0; i < total; i++) {
        if (node_hub_get_conn_state(s_power_wait_tmp[i].mac) != HUB_CONN_STATE_WAITING) continue;
        s_power_wait_tmp[count++] = s_power_wait_tmp[i];
    }
    bool changed = count != s_power_wait_count_prev;
    for (int i = 0; !changed && i < count; i++) changed = !node_display_equal(&s_power_wait_tmp[i], &s_power_wait_nodes[i]);
    if (changed) {
        memcpy(s_power_wait_nodes, s_power_wait_tmp, sizeof(node_hub_node_t) * count);
        s_power_wait_count_prev = count;
        lv_indev_reset(NULL, s_power_wait_list);
        lv_obj_clean(s_power_wait_list);
        for (int i = 0; i < count; i++) {
            lv_obj_t *row = lv_list_add_button(s_power_wait_list, NULL, "");
            lv_obj_set_style_text_font(row, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_set_user_data(row, &s_power_wait_nodes[i]);   /* 영구 PSRAM 버퍼(센스 대기 줄과 같은 이유) */
            lv_obj_add_event_cb(row, cb_sensor_item_clicked, LV_EVENT_CLICKED, NULL);   /* 같은 연결 확인창 */
        }
        if (count) lv_obj_remove_flag(s_power_wait_list, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_power_wait_list, LV_OBJ_FLAG_HIDDEN);
    }
    for (int i = 0; i < count; i++) {
        lv_obj_t *row = lv_obj_get_child(s_power_wait_list, i);
        lv_obj_t *lbl = row ? lv_obj_get_child(row, 0) : NULL;
        if (!lbl) continue;
        ui_str_id_t status_id = STR_STATUS_CONNECTING;
        if (node_hub_slot_gate(s_power_wait_nodes[i].mac, NULL) != NODE_GATE_OK) status_id = STR_STATUS_QUOTA_FULL;   /* 원격 자리 4개가 다 연결됨 */
        const char *txt = pending_row_text(s_power_wait_nodes[i].mac, s_power_wait_nodes[i].name, status_id);
        if (strcmp(lv_label_get_text(lbl), txt) != 0) lv_label_set_text(lbl, txt);
    }
    return count > 0;
}

static void refresh_power_control_panel(void)
{
    power_dash_text_t *T = s_power_dash_txt;   /* 2026-11-12 — 버퍼는 PSRAM(스택에 두지 않음) */
    if (!T) return;
    bool any_remote = refresh_power_wait_list();   /* 2026-11-18 — 대기 중인 원격 기기 */
    for (int i = 0; i < POWER_RELAY_COUNT; i++) {
        if (!s_power_dash_row_label[i]) continue;
        if (power_relay_is_remote(i) && s_power_dash_row[i]) {   /* 2026-11-18 — 연결된 원격 자리만 */
            bool shown = power_relay_is_shown(i);
            if (shown) any_remote = true;
            if (shown == lv_obj_has_flag(s_power_dash_row[i], LV_OBJ_FLAG_HIDDEN)) {
                if (shown) lv_obj_remove_flag(s_power_dash_row[i], LV_OBJ_FLAG_HIDDEN);
                else lv_obj_add_flag(s_power_dash_row[i], LV_OBJ_FLAG_HIDDEN);
            }
            if (!shown) continue;
        }
        const power_relay_config_t *cfg = power_relay_get_config(i);
        char default_name[POWER_RELAY_ALIAS_MAX_LEN];
        relay_default_name(i, default_name, sizeof(default_name));
        const char *disp = (cfg && cfg->alias[0] != '\0') ? power_relay_get_alias_display(i) : default_name;  /* 10-05 — 로마자 */
        bool on = power_relay_get_commanded_on(i);
        /* 2026-10-18(보릴 6단계) — 원격릴레이는 보릴이 확인한 실제 상태만(사용자 결정). 확인 전 "확인 중", 끊기면 "연결 끊김" */
        power_remote_status_t rs = { 0 };
        bool remote = power_relay_is_remote(i);
        if (remote) {
            power_relay_get_remote_status(i, &rs);
            on = rs.state != POWER_REMOTE_DISCONNECTED && rs.actual_on;
            if (s_power_dash_row_signal[i]) {
                update_signal_widget(s_power_dash_row_signal[i], rs.state != POWER_REMOTE_DISCONNECTED && rs.has_rssi, rs.rssi, false,
                                     rs.state == POWER_REMOTE_DISCONNECTED || rs.near_orphan);
            }
        }

        /* 2026-09-17(사용자 지시 — "센서처럼 설정된 값이 나열되야되... Turn ~ Up to [값]까지만") —
         * 문장형 골격을 짧게 요약(오차/단위는 제외). 팝업 문장과 순서 일치시킴(build_relay_popup
         * 참고) — 여기서 별도 헬퍼 함수를 안 쓰는 이유는 그 헬퍼들이 이 함수보다 파일 뒤쪽
         * (팝업 섹션)에 있어서 순방향 선언 없이는 못 씀, 그래서 최소한만 직접 계산 */
        char *value_buf = T->value;
        const size_t vcap = sizeof(T->value);
        value_buf[0] = 0;
        if (cfg && cfg->manual_override) {
            /* 2026-09-18(Manual Override, 사용자 설계 — "On by manual override" 식). 2026-11-12(사용자 결정) — 남은 시간(자동 해제가
             * 있으면, 분 단위 올림)과 강제가 풀리면 돌아갈 방식까지: "강제 켬, 25분 -> 센서 AI"(비트맵 글꼴에 →·가 없어 ASCII —
             * STR_SENTENCE_ARROW 주석) */
            char *rem = T->rem, *ret = T->ret;
            rem[0] = 0;
            uint32_t sec;
            if (power_relay_manual_remaining_sec(i, &sec)) {
                fmt_duration(T->dur, sizeof(T->dur), (sec + 59) / 60 * 60);
                snprintf(rem, sizeof(T->rem), ", %s", T->dur);
            }
            relay_mode_name(relay_return_mode(i), ret, sizeof(T->ret));
            snprintf(value_buf, vcap, "%s%s %s %s",
                     ui_str(cfg->manual_override_on ? STR_MSG_OVERRIDE_ON_SUMMARY : STR_MSG_OVERRIDE_OFF_SUMMARY), rem,
                     ui_str(STR_SENTENCE_ARROW), ret);
        } else if (cfg && cfg->active && power_relay_get_timer(i) && power_relay_get_timer(i)->timer_mode) {
            /* 2026-10-09(할 일 AG) — 동작 = 타이머 */
            fill_timer_summary(value_buf, vcap, power_relay_get_timer(i));
        } else if (cfg && cfg->active && cfg->configured) {
            /* 2026-09-17(근본 재설계 — Y·Z는 독립값, direction에서 역산 안 함) — 팝업과
             * 똑같이 cfg->y_rises/z_turns_on을 그대로 읽음. direction으로부터 되짚어 만들면
             * 사용자가 실제로 고른 조합과 다른 문장이 나오는 게 반복 재현된 버그였음 */
            const char *action = ui_str(cfg->z_turns_on ? STR_STATUS_RELAY_ON : STR_STATUS_RELAY_OFF);
            const char *chan_name = ui_str(cfg->chan_type == SENSOR_CHAN_CO2_PPM
                                            ? STR_CHANNEL_NAME_CO2 : STR_CHANNEL_NAME_TEMP);
            const char *dir_name = ui_str(cfg->y_rises ? STR_DIRECTION_NAME_UPTO : STR_DIRECTION_NAME_BELOW);
            float center = (cfg->on_threshold + cfg->off_threshold) / 2.0f;
            bool neg = center < 0.0f;
            float av = fabsf(center);
            char num_buf[16];
            if (cfg->chan_type == SENSOR_CHAN_CO2_PPM) {
                snprintf(num_buf, sizeof(num_buf), "%s%d", neg ? "-" : "", (int)(av + 0.5f));
            } else {
                int whole = (int)av;
                int frac = (int)((av - (float)whole) * 10.0f + 0.5f);
                if (frac >= 10) { frac -= 10; whole += 1; }
                snprintf(num_buf, sizeof(num_buf), "%s%d.%d", neg ? "-" : "", whole, frac);
            }
            /* 2026-10-03 — 언어별 어순 틀(STR_FMT_RELAY_SUMMARY, 웹도 같은 틀) */
            fill_relay_summary(value_buf, vcap, action, chan_name, dir_name, num_buf);
        } else {
            /* 2026-09-17(사용자 지시 — "빈 칸에 '아직 설정 전'이라는 표기라도 하지") */
            snprintf(value_buf, vcap, "%s", ui_str(STR_RELAY_NOT_CONFIGURED));
        }
        if (remote && rs.state == POWER_REMOTE_DISCONNECTED) {
            snprintf(value_buf, vcap, "%s", ui_str(STR_RELAY_REMOTE_DISCONNECTED));
        } else if (remote && rs.state == POWER_REMOTE_PENDING) {
            snprintf(value_buf, vcap, "%s", ui_str(STR_RELAY_REMOTE_PENDING));
        }

        snprintf(T->buf, sizeof(T->buf), "%s|%d|%s", disp, on ? 1 : 0, value_buf);
        if (strcmp(T->buf, T->last[i]) == 0) continue;
        memcpy(T->last[i], T->buf, sizeof(T->last[i]));

        lv_label_set_text(s_power_dash_row_label[i], disp);
        lv_label_set_text(s_power_dash_row_value[i], value_buf);
        /* 2026-09-17(사용자 지시 — 전원 심볼 아이콘) — 텍스트는 고정, 색만 On/Off로 토글 */
        lv_obj_set_style_text_color(s_power_dash_row_status[i],
                                     on ? lv_palette_main(LV_PALETTE_GREEN) : lv_palette_main(LV_PALETTE_GREY), 0);
    }
    if (s_power_remote_title && any_remote == lv_obj_has_flag(s_power_remote_title, LV_OBJ_FLAG_HIDDEN)) {   /* 2026-11-18 — 원격이 하나도 없으면 소제목도 숨김 */
        if (any_remote) lv_obj_remove_flag(s_power_remote_title, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_power_remote_title, LV_OBJ_FLAG_HIDDEN);
    }
}

/* ---- 2026-11-18(사용자 결정) — 브릿지 번호를 콘이 정함(can_bridge.c 주석) ----
 * 모르는 브릿지가 있으면 대시보드 타이머(팝업이 없을 때만 돎)가 팝업을 띄움. 그 브릿지는 초록 LED가 빠르게 깜빡임.
 * 웹에서 먼저 고르거나 그 브릿지가 사라지면 팝업 자체 타이머가 닫음. 닫기 단추 없음(골라야 그 브릿지가 동작함) */
static lv_obj_t   *s_bridge_ask_box = NULL;
static lv_timer_t *s_bridge_ask_timer = NULL;
static uint8_t     s_bridge_ask_mac[6];

static void bridge_mac_str(const uint8_t *mac, char *out, size_t cap)
{
    snprintf(out, cap, "%02X:%02X:%02X:%02X:%02X:%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void bridge_ask_close(void)
{
    if (!s_bridge_ask_box) return;
    lv_obj_t *overlay = lv_obj_get_parent(s_bridge_ask_box);
    lv_obj_delete(overlay);   /* LV_EVENT_DELETE에서 타이머·포인터 정리 */
    resume_bg_timers();
}

static void cb_bridge_ask_deleted(lv_event_t *e)
{
    (void)e;
    s_bridge_ask_box = NULL;
    if (s_bridge_ask_timer) { lv_timer_delete(s_bridge_ask_timer); s_bridge_ask_timer = NULL; }
}

static void bridge_ask_check(lv_timer_t *t)
{
    (void)t;
    uint8_t mac[6];
    if (!can_bridge_role_ask(mac, NULL) || memcmp(mac, s_bridge_ask_mac, 6) != 0) bridge_ask_close();
}

static void cb_bridge_ask_choice(lv_event_t *e)
{
    uint8_t idx = (uint8_t)(intptr_t)lv_event_get_user_data(e);
    can_bridge_role_assign(s_bridge_ask_mac, idx);
    bridge_ask_close();
}

static void show_bridge_ask_popup(const uint8_t *mac, uint8_t suggest)
{
    memcpy(s_bridge_ask_mac, mac, 6);
    lv_obj_t *box = create_modal();
    s_bridge_ask_box = box;
    lv_obj_add_event_cb(box, cb_bridge_ask_deleted, LV_EVENT_DELETE, NULL);
    create_modal_title(box, STR_TITLE_BRIDGE_NEW, MODAL_KIND_NORMAL);

    char ms[20];
    bridge_mac_str(mac, ms, sizeof(ms));
    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text_fmt(msg, ui_str(STR_MSG_BRIDGE_ASK_FMT), ms);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    static const ui_str_id_t s_btn[CAN_BRIDGE_MAX_BRIDGES] = { STR_BTN_BRIDGE_1, STR_BTN_BRIDGE_2 };
    for (int b = 0; b < CAN_BRIDGE_MAX_BRIDGES; b++) {
        lv_obj_t *btn = add_modal_button(btn_row, s_btn[b], cb_bridge_ask_choice, (void *)(intptr_t)b);
        lv_obj_set_width(btn, LV_SIZE_CONTENT);
        /* 제안 번호(주인 없는 번호, 없으면 주인이 연결 안 된 번호)만 기본 파랑, 다른 쪽은 회색 */
        if (b != suggest) lv_obj_set_style_bg_color(btn, lv_palette_main(LV_PALETTE_GREY), 0);
    }
    s_bridge_ask_timer = lv_timer_create(bridge_ask_check, 1000, NULL);
}

/* 브릿지 줄을 누름 — 번호·안테나·MAC·상태, [다시 정하기](번호를 비우고 다시 묻기) */
static void cb_bridge_reassign_confirmed(void *ctx)
{
    can_bridge_role_release((uint8_t)(intptr_t)ctx);
}

static void cb_bridge_reassign(lv_event_t *e)
{
    intptr_t idx = (intptr_t)lv_event_get_user_data(e);
    cb_modal_close(e);
    show_confirm_popup(ui_str(STR_MSG_BRIDGE_REASSIGN_CONFIRM), MODAL_KIND_WARNING, cb_bridge_reassign_confirmed, (void *)idx);
}

static void cb_bridge_row_tap(lv_event_t *e)
{
    uint8_t idx = (uint8_t)(intptr_t)lv_event_get_user_data(e);
    uint8_t mac[6];
    bool has = can_bridge_role_mac(idx, mac);
    char ms[20] = "-";
    if (has) bridge_mac_str(mac, ms, sizeof(ms));
    static const ui_str_id_t s_st[] = { STR_BRIDGE_STATE_OK, STR_BRIDGE_STATE_SETTING, STR_BRIDGE_STATE_NORESP, STR_BRIDGE_STATE_ABSENT };
    can_bridge_state_t st = can_bridge_bridge_state(idx, NULL);
    const char *stxt = ui_str(can_bridge_bus_error() ? STR_BRIDGE_STATE_CANERR : s_st[st]);

    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_BRIDGE, MODAL_KIND_NORMAL);
    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text_fmt(msg, ui_str(STR_MSG_BRIDGE_INFO_FMT), (unsigned)idx + 1,
                          ui_str(idx == 0 ? STR_BRIDGE_ANT_IN : STR_BRIDGE_ANT_OUT), ms, stxt);
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CLOSE, cb_modal_close, NULL);
    if (has) add_modal_button(btn_row, STR_BTN_BRIDGE_REASSIGN, cb_bridge_reassign, (void *)(intptr_t)idx);
}

/* 2026-10-18 — 요약의 브릿지 줄. CAN 버스 문제면 두 줄 모두 "CAN 오류"(브릿지별 문제가 아님) */
static void refresh_bridge_status_line(void)
{
    bool bus_err = can_bridge_bus_error();
    for (uint8_t b = 0; b < CAN_BRIDGE_MAX_BRIDGES; b++) {
        if (!s_bridge_status_label[b]) continue;
        char buf[64];
        uint8_t ch = 0;
        can_bridge_state_t st = can_bridge_bridge_state(b, &ch);
        static const ui_str_id_t s_st[] = { STR_BRIDGE_STATE_OK, STR_BRIDGE_STATE_SETTING, STR_BRIDGE_STATE_NORESP, STR_BRIDGE_STATE_ABSENT };
        const char *stxt = ui_str(bus_err ? STR_BRIDGE_STATE_CANERR : s_st[st]);
        if (ch) snprintf(buf, sizeof(buf), ui_str(STR_FMT_BRIDGE_ITEM), (unsigned)b + 1, (unsigned)ch, stxt);
        else snprintf(buf, sizeof(buf), ui_str(STR_FMT_BRIDGE_ITEM_NOCH), (unsigned)b + 1, stxt);
        if (strcmp(lv_label_get_text(s_bridge_status_label[b]), buf) != 0) lv_label_set_text(s_bridge_status_label[b], buf);
    }
}

static void refresh_dashboard(lv_timer_t *t)
{
    (void)t;
    refresh_power_control_panel();
    refresh_bridge_status_line();
    {   /* 2026-11-18 — 모르는 브릿지(이 타이머는 팝업이 없을 때만 돎) */
        uint8_t mac[6], sug = 0;
        if (!s_bridge_ask_box && can_bridge_role_ask(mac, &sug)) show_bridge_ask_popup(mac, sug);
    }

    /* 2026-09-11(SD 신뢰성 재설계 항목4) — 쓰기경로(node_hub.c recv_cb, LVGL 태스크 아님)가
     * SD I/O 실패를 만났으면 여기(LVGL 태스크, 매 틱)서 test-and-clear로 가져와 회로차단기를
     * 세움 — 읽기실패와 마찬가지로 사용자에게 알리고 재연결/포맷으로 대응하게 함 */
    if (stats_store_take_write_io_error()) {
        mark_sd_io_fail("measurement save (write)");
        refresh_storage_status_label();
    }
    refresh_flash_usage_label();   /* 2026-10-15 — 값이 바뀐 때만 다시 그림 */
    {   /* 2026-10-14(SD 개선 1단계) — sd_health가 잡은 이상(다시 읽기 불일치, FAT1/FAT2 불일치 등)도 같은 경로(5009 → ntfy 푸시) */
        char why[64];
        if (sd_health_take_pending(why, sizeof(why))) {
            mark_sd_io_fail(why);
            refresh_storage_status_label();
        }
    }

    /* 2026-08-21 — 웹 대시보드 URL(사용자 지시). IP는 WiFi 재연결 등으로 바뀔 수 있어서
     * 매 틱 다시 읽음(가벼운 문자열 비교라 비용 무시 가능) — 없으면(빈 문자열) 숨김 */
    /* 2026-11-23 — QR과 같은 판단(원격이면 웹앱 주소까지만 — 뒤의 접속 정보는 안 보임) */
    /* 2026-12-01(사용자 결정) — 한 줄에 "로컬 <IP> · 인터넷" 두 링크. 서버에 안 붙어 있으면 인터넷은 회색 "연결 안 됨"(누를 수 없음) */
    {
        const char *ip = wifi_sta_get_own_ip_str();
        bool net = cloud_link_is_connected();
        char loc[48];
        if (ip[0]) snprintf(loc, sizeof(loc), "%s", ui_str(STR_WEB_LOCAL)); else loc[0] = '\0';   /* 사설 주소는 QR 팝업에 나옴(사용자 12-01) */
        if (strcmp(lv_label_get_text(s_web_url_label), loc) != 0) lv_label_set_text(s_web_url_label, loc);
        if (ip[0]) lv_obj_remove_flag(s_web_url_label, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_web_url_label, LV_OBJ_FLAG_HIDDEN);
        const char *nt = ui_str(net ? STR_WEB_NET : STR_WEB_NET_OFF);
        if (strcmp(lv_label_get_text(s_web_net_label), nt) != 0) {
            lv_label_set_text(s_web_net_label, nt);
            lv_obj_set_style_text_color(s_web_net_label, lv_palette_main(net ? LV_PALETTE_BLUE : LV_PALETTE_GREY), 0);
            lv_obj_set_style_text_decor(s_web_net_label, net ? LV_TEXT_DECOR_UNDERLINE : LV_TEXT_DECOR_NONE, 0);
            if (net) lv_obj_add_flag(s_web_net_label, LV_OBJ_FLAG_CLICKABLE); else lv_obj_remove_flag(s_web_net_label, LV_OBJ_FLAG_CLICKABLE);
        }
        if (ip[0] || net) lv_obj_remove_flag(s_web_row, LV_OBJ_FLAG_HIDDEN); else lv_obj_add_flag(s_web_row, LV_OBJ_FLAG_HIDDEN);
    }

    refresh_network_right_zone();  /* 2026-08-29 — 설정탭 네트워크 행의 우측(IP/SSID/찾기) */

    /* 2026-08-21 — 요약 둘째줄, 내부/PSRAM 여유메모리 상시 표시(사용자 지시) */
    char mem_i[16], mem_p[16];
    uint32_t free_internal_now = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    format_bytes_human(free_internal_now, mem_i, sizeof(mem_i));
    format_bytes_human((uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), mem_p, sizeof(mem_p));
    /* 2026-09-09(사용자 지시 — "항목 표기에 콜론이 어떤건 붙고 어떤 건 안 붙어있어, 다
     * 붙여줘") — 콜론 앞 공백 제거, 다른 라벨들("%s: ...")과 통일 */
    lv_label_set_text_fmt(s_mem_status_label, "%s: I = %s / P = %s", ui_str(STR_LABEL_MEMORY), mem_i, mem_p);

    /* 2026-09-10(사용자 설계 — "CNTL 메모리 밑에 SD 용량도 표시... 9:1 비율... 90%가 될 때
     * 10%만큼 오래된 걸 지운다") — SD 원격 조회는 매 틱(1초)마다 하기엔 낭비라 5초마다만.
     * Picture는 캠 사진저장 자체가 아직 미구현(미정)이라 항상 0 사용(예산은 그대로 계산돼
     * 표시됨) */
    static int s_storage_check_tick = 0;
    if (++s_storage_check_tick >= 5) {
        s_storage_check_tick = 0;
        refresh_storage_status_label();  /* 2026-09-10 재설계 — 실제 계산/표시 로직은
            SD 상태/복구 섹션의 refresh_storage_status_label()로 이동(탭 팝업에서 재연결/
            포맷 직후에도 즉시 재사용해야 해서 공용 함수로 뺌, [[project_cntl_sd_reliability_redesign_2026_09_10]]).
            2026-09-26부터 RAM 값만 읽음(SD I/O 없음) */
    }
    /* 2026-09-26 — 정리는 파일처리 태스크(storage_mgr)에서 일어나고, 안내 팝업만 여기(LVGL
     * 태스크)서 띄움(test-and-clear) */
    {
        uint32_t deleted[STORAGE_AREA_COUNT] = { 0 };
        if (storage_mgr_take_cleanup(deleted)) {
            for (int a = 0; a < STORAGE_AREA_COUNT; a++) {
                if (deleted[a] > 0) show_storage_cleanup_popup(ui_str(s_storage_area_name[a]), deleted[a]);
            }
        }
    }
    /* 2026-09-07(임시 진단 — 내부RAM 서서히 감소 원인 추적) — 10초마다(이 틱이 1초 주기라
     * 10번째마다) 전체 추이를 로그로 남김. stats_store_append() 안쪽 진단과 대조용 */
    static int s_mem_log_tick = 0;
    if (++s_mem_log_tick >= 10) {
        s_mem_log_tick = 0;
        ESP_LOGD(TAG, "MEMDIAG periodic internal free=%u", (unsigned)free_internal_now);
    }

    if (!s_dash_nodes || !s_dash_nodes_prev) return;  /* PSRAM 할당 실패 시(극히 드묾) */

    /* 판넬1: 요약 — 페어링된(연결된) 장치 전부(CAM+SENS), 정상 표시 */
    int total = node_hub_get_nodes(HUB_NODE_KIND_UNKNOWN, s_dash_nodes, NODE_HUB_MAX_NODES);

    bool dash_changed = (total != s_dash_count_prev);
    for (int i = 0; !dash_changed && i < total; i++) {
        if (!node_display_equal(&s_dash_nodes[i], &s_dash_nodes_prev[i])) dash_changed = true;
        /* 2026-09-04 버그수정 — node_display_equal()은 mac/kind/ever_paired/name만 봐서
         * conn_state(끊기 시 PAIRED->ORPHAN)는 변화로 안 잡힘. 그래서 끊기 직후에도 이
         * 노드가 node_hub_get_nodes()의 last_seen_ms 타임아웃(응답성*6)에 걸려 목록에서
         * 빠지기 전까지 요약판넬 행이 안 지워지고 남아있었음(실기 확인: 끊기 후에도
         * 한동안 "연결중"으로 보임) — conn_state 변화도 직접 비교해서 즉시 재생성 트리거 */
        else if (s_dash_nodes[i].conn_state != s_dash_nodes_prev[i].conn_state) dash_changed = true;
    }
    /* 2026-09-08(연결 기능 주화면 이관) — Summary의 장치별 행(구 s_summary_list)은 없앰,
     * Sensor/Camera 판넬로 이관. dash_changed/s_dash_nodes_prev/s_dash_count_prev 자체는
     * 아래 Sensor/Camera 대시 목록 재생성 판단에 계속 씀 */
    if (dash_changed) {
        memcpy(s_dash_nodes_prev, s_dash_nodes, sizeof(node_hub_node_t) * total);
        s_dash_count_prev = total;
    }

    /* 판넬2: 측정기 — 2026-09-08(연결 기능 주화면 이관, 사용자 설계) — 값 표시(구
     * append_sensor_value_row/s_sensor_todo)는 없애고 Summary의 실시간 순시치 블록이
     * 대신 담당(아래 refresh_summary_live_values 참고). 여기는 카메라 판넬과 완전히 같은
     * "연결됨" 장치행 목록만 */
    node_hub_node_t sens_nodes[NODE_HUB_MAX_NODES];
    uint8_t             sens_macs[NODE_HUB_MAX_NODES][6];
    int sens_count = 0;
    for (int i = 0; i < total; i++) {
        if (s_dash_nodes[i].kind != HUB_NODE_KIND_SENS) continue;
        if (node_hub_get_conn_state(s_dash_nodes[i].mac) == HUB_CONN_STATE_WAITING) continue;
        sens_nodes[sens_count] = s_dash_nodes[i];
        memcpy(sens_macs[sens_count], s_dash_nodes[i].mac, 6);
        sens_count++;
    }

    if (dash_changed) {
        lv_indev_reset(NULL, s_sensor_dash_list);
        lv_obj_clean(s_sensor_dash_list);
        for (int i = 0; i < sens_count && i < NODE_HUB_MAX_NODES; i++) {
            lv_obj_t *row = lv_obj_create(s_sensor_dash_list);
            lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
            lv_obj_set_style_border_width(row, 0, 0);
            lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
            lv_obj_set_style_pad_all(row, 0, 0);
            /* 2026-09-09(사용자 발견 — PRESSED 하이라이트를 넣고 보니 "탭 가능 영역이 딱
             * 글씨 높이만큼이었어") — 행 사이 간격(pad_row, 리스트 쪽)은 그대로 두고 행
             * 자신의 상하 패딩만 최대한 키워서 탭 영역을 넓힘("최대한 넓혀").
             * 2026-09-15(사용자 지시 — "센서 목록 줄간격은 더 못 줄이나?... 12 Px로",
             * 이어서 "4PX 더 줄여도 될 듯") — T/H/C/A 값이 추가돼 줄이 길어진 만큼 줄여도
             * 됨(카메라 목록은 그대로 16 유지) */
            lv_obj_set_style_pad_ver(row, 8, 0);
            lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
            /* 2026-09-09(사용자 재설계 — "전계강도를 가장 왼쪽으로... 전계강도+공백1칸+
             * 장치명...+> 표시는 우측 정렬") — SPACE_BETWEEN을 버리고 순서(signal->label->
             * chevron)+label의 flex_grow(1)로 배치: signal-label 사이는 pad_column의 좁은
             * 고정 간격, label이 남는 폭을 다 먹어서 chevron이 자동으로 행 오른쪽 끝에 붙음 */
            lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_column(row, 8, 0);
            lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_set_user_data(row, (void *)(uintptr_t)i);
            lv_obj_add_event_cb(row, cb_sensor_dash_row_clicked, LV_EVENT_CLICKED, NULL);
            /* 2026-09-09(사용자 설계 — "탭 가능한건지, 눌리긴 했는지 확인할 방법") — 눌리는
             * 순간 배경 하이라이트(별도 이벤트 코드 없이 LVGL PRESSED 상태 스타일만) */
            lv_obj_set_style_bg_color(row, lv_palette_main(LV_PALETTE_GREY), LV_STATE_PRESSED);
            lv_obj_set_style_bg_opa(row, LV_OPA_30, LV_STATE_PRESSED);

            lv_obj_t *signal = create_signal_widget(row);

            /* 2026-09-15(사용자 설계 — "각 센서별로 T,H,C,A로 값을 표기", "측정값은 >
             * 왼쪽에 붙는 우정렬") — 기존 라벨(Alias/M/Bat, 자연폭)과 별개로 값 전용
             * 라벨을 새로 둠(flex_grow+우정렬)해서 ">" 바로 앞까지 밀착시킴 */
            lv_obj_t *label = lv_label_create(row);
            lv_obj_set_style_text_font(label, ui_font_get(UI_FONT_SIZE_18), 0);

            /* 2026-09-15(사용자 지적 — "센서 판넬 줄 간격이 벌어졌어") — width를 LV_PCT(100)
             * 로 명시했던 게 flex_grow와 충돌해서 줄바꿈을 유발, 행이 2줄로 늘어졌던 버그.
             * flex_grow만으로 충분(주축 폭은 grow가 정함, text_align은 그 결과 폭 기준으로
             * 적용됨) */
            lv_obj_t *value = lv_label_create(row);
            lv_obj_set_flex_grow(value, 1);
            lv_obj_set_style_text_font(value, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_set_style_text_align(value, LV_TEXT_ALIGN_RIGHT, 0);

            lv_obj_t *chevron = lv_label_create(row);
            lv_label_set_text(chevron, ">");
            lv_obj_set_style_text_font(chevron, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_add_style(chevron, &style_text_muted, 0);

            s_sensor_dash_row_objs[i] = label;
            s_sensor_dash_row_value[i] = value;
            s_sensor_dash_row_signal[i] = signal;
            memcpy(s_sensor_dash_row_macs[i], sens_macs[i], 6);
            /* 2026-09-09(사용자 설계 — "장치명은 접속해온 장치가 제시하는 이름... 코드
             * 내에서는 항상 장치명을 ID로 사용... Alias는 표기용... 지정돼 있으면 Alias를
             * 쓰고 지정 안 돼있으면 장치명을 씀") — name은 절대 안 건드리고 항상 진짜
             * 장치명, alias는 표시용으로만 쓰는 별도 필드(빈 문자열=미지정) */
            strncpy(s_sensor_dash_row_names[i], sens_nodes[i].name, ESP_NOW_LINK_NAME_LEN - 1);
            s_sensor_dash_row_names[i][ESP_NOW_LINK_NAME_LEN - 1] = '\0';
            strncpy(s_sensor_dash_row_alias[i], device_config_get_alias_display(sens_macs[i]),
                    sizeof(s_sensor_dash_row_alias[i]) - 1);
            s_sensor_dash_row_alias[i][sizeof(s_sensor_dash_row_alias[i]) - 1] = '\0';
            s_sensor_dash_row_last_text[i][0] = '\0';
            s_sensor_dash_row_last_value_text[i][0] = '\0';
        }
        s_sensor_dash_row_count = (sens_count < NODE_HUB_MAX_NODES) ? sens_count : NODE_HUB_MAX_NODES;
    }
    for (int i = 0; i < s_sensor_dash_row_count; i++) {
        hub_conn_state_t st = node_hub_get_conn_state(s_sensor_dash_row_macs[i]);
        char buf[96];
        /* 표시용으로만 여기서 alias-or-name 선택(지역 변수) — name 필드 자체는 절대 안 바뀜 */
        const char *display_name = (s_sensor_dash_row_alias[i][0] != '\0')
                                    ? s_sensor_dash_row_alias[i] : s_sensor_dash_row_names[i];
        /* 2026-09-15(사용자 지시 — "Active도 없앨 수 있겠네... wifi 아이콘 색"으로 대체) —
         * "(Active)"/"(Paired)" 텍스트 제거, signal 위젯 색으로만 표현 */
        int n = snprintf(buf, sizeof(buf), "%s", display_name);
        /* 2026-09-15(사용자 지시 — "Measure 10S => M 10S, Battery xxxx -> Bat xx%만 남기면,
         * 공간이 많이 확보되니까") — 값 블록(T/H/C/A) 넣을 공간 확보용 압축 */
        /* 2026-09-18 — getter는 이제 미설정이어도 항상 유효한 값(디폴트)을 반환하므로,
         * "명시적으로 설정했는가"는 별도 is_set()으로 확인(interval_sec>0으로는 더 이상
         * 구분 불가 — 디폴트도 항상 0보다 큼) */
        /* 2026-10-01(사용자 지시 — "기본값도 표시") — 예전엔 직접 설정한 센서만 표시해서, 한 번도 안 바꾼 센서(SHT45)는
         * 측정 주기가 안 보였음. 기본값(15초)은 센스 펌웨어 기본값과 같아 실제 동작과 어긋나지 않음 */
        uint32_t interval_sec = device_config_get_sens_sample_interval_sec(s_sensor_dash_row_macs[i]);
        if (n > 0 && (size_t)n < sizeof(buf)) {
            n += snprintf(buf + n, sizeof(buf) - (size_t)n, " / %s %us",
                          ui_str(STR_LABEL_MEASURE_TINY), (unsigned)interval_sec);
        }

        char value_buf[96];
        int vn = 0;
        value_buf[0] = '\0';
        for (int j = 0; j < sens_count; j++) {
            if (memcmp(sens_macs[j], s_sensor_dash_row_macs[i], 6) != 0) continue;
            if (sens_nodes[j].has_deepsleep_stats && n > 0 && (size_t)n < sizeof(buf)) {
                char batt[24];
                format_battery_tiny(batt, sizeof(batt), sens_nodes[j].battery_pct);
                n += snprintf(buf + n, sizeof(buf) - (size_t)n, " / %s", batt);
            }
            /* 2026-09-15(사용자 설계 — "각 센서별로 T, H, C, A로 값을 표기") — 그 기기가
             * 실제로 보고하는 채널만, chan_type 순서 그대로 */
            if (sens_nodes[j].has_sensor_data) {
                for (int c = 0; c < sens_nodes[j].chan_count && vn < (int)sizeof(value_buf) - 1; c++) {
                    char tag = sens_row_chan_letter(sens_nodes[j].chan_type[c]);
                    if (!tag) continue;
                    ui_str_id_t label_id, unit_id;
                    if (!chan_type_to_strs(sens_nodes[j].chan_type[c], &label_id, &unit_id)) continue;
                    (void)label_id;
                    if (vn > 0) vn += snprintf(value_buf + vn, sizeof(value_buf) - (size_t)vn, " ");
                    if (!sens_nodes[j].chan_ok[c]) {
                        vn += snprintf(value_buf + vn, sizeof(value_buf) - (size_t)vn, "%c:%s",
                                       tag, ui_str(STR_SENSOR_VALUE_PENDING));
                    } else if (sens_nodes[j].chan_invalid[c]) {
                        vn += snprintf(value_buf + vn, sizeof(value_buf) - (size_t)vn, "%c:%s",
                                       tag, ui_str(STR_SENSOR_VALUE_INVALID));
                    } else {
                        int scaled = (int)(sens_nodes[j].chan_val[c] * 100.0f + 0.5f);
                        vn += snprintf(value_buf + vn, sizeof(value_buf) - (size_t)vn, "%c: %d.%02d%s",
                                       tag, scaled / 100, scaled % 100, ui_str(unit_id));
                    }
                }
            }
            {
                uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
                uint32_t timeout_ms = node_hub_node_timeout_ms(&sens_nodes[j]);
                uint32_t elapsed_ms = now_ms - sens_nodes[j].last_seen_ms;
                /* 2026-09-15(사용자 설계) — 타임아웃의 80% 이상 지나면 "오르판 가기 직전"
                 * 경고로 빨강. 그 전까지는 PAIRED=정상 딥슬립(녹색) */
                bool near_orphan = (timeout_ms > 0) && ((uint64_t)elapsed_ms * 10 >= (uint64_t)timeout_ms * 8);
                update_signal_widget(s_sensor_dash_row_signal[i], sens_nodes[j].has_rssi, sens_nodes[j].rssi,
                                      st == HUB_CONN_STATE_ACTIVE, near_orphan);
            }
            break;
        }
        if (strcmp(s_sensor_dash_row_last_text[i], buf) != 0) {
            lv_label_set_text(s_sensor_dash_row_objs[i], buf);
            strncpy(s_sensor_dash_row_last_text[i], buf, sizeof(s_sensor_dash_row_last_text[i]) - 1);
            s_sensor_dash_row_last_text[i][sizeof(s_sensor_dash_row_last_text[i]) - 1] = '\0';
        }
        /* 2026-09-15(사용자 지시 — "- 가 측정값 왼쪽 앞에 붙도록") */
        char value_disp[100];
        if (vn > 0) snprintf(value_disp, sizeof(value_disp), "- %s", value_buf);
        else value_disp[0] = '\0';
        if (strcmp(s_sensor_dash_row_last_value_text[i], value_disp) != 0) {
            lv_label_set_text(s_sensor_dash_row_value[i], value_disp);
            strncpy(s_sensor_dash_row_last_value_text[i], value_disp, sizeof(s_sensor_dash_row_last_value_text[i]) - 1);
            s_sensor_dash_row_last_value_text[i][sizeof(s_sensor_dash_row_last_value_text[i]) - 1] = '\0';
        }
    }

    bool sensor_connected = (sens_count > 0);
    if (sensor_connected) {
        lv_obj_add_flag(s_sensor_empty, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_sensor_dash_list, LV_OBJ_FLAG_HIDDEN);
    } else {
        /* 2026-09-09(사용자 지적 — "No xxx device는... 대기 중인 것도 없고 연결된 것도
         * 없을 때만 이게 보여") — 대기중 목록(s_sensor_row_count, refresh_sensor_list의
         * 자체 1초 타이머가 관리하는 전역 변수)까지 같이 봐서 정말 아무 것도 없을 때만
         * "없음" 문구를 보여줌 */
        if (s_sensor_row_count == 0) lv_obj_remove_flag(s_sensor_empty, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_sensor_empty, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_sensor_dash_list, LV_OBJ_FLAG_HIDDEN);
    }
    /* 판넬3: 카메라 — 페어링된 CAM을 전부 모아 드롭다운을 채우고, 지금 선택된 CAM이 여전히
     * 그 안에 있으면 유지·아니면 첫 번째로 자동 폴백(2026-08-05, 여러 CAM 동시 페어링 지원
     * — select_camera()/rebuild_camera_dropdown_if_changed() 참고, 위 함수 설명 참고) */
    node_hub_node_t cam_nodes[NODE_HUB_MAX_NODES];
    uint8_t            cam_macs[NODE_HUB_MAX_NODES][6];
    int cam_count = 0;
    for (int i = 0; i < total; i++) {
        /* 2026-08-10 connectionless 모델 — WAITING이 아니면(PAIRED든 ACTIVE든) 계속
         * "아는 카메라"로 취급. CAM이 딥슬립 사이 무선 무응답 구간(라디오 레벨 paired=false)
         * 이어도 목록/판넬이 깜빡이며 빠졌다 나왔다 하지 않게 함(사용자 지적) */
        if (s_dash_nodes[i].kind != HUB_NODE_KIND_CAM) continue;
        if (node_hub_get_conn_state(s_dash_nodes[i].mac) == HUB_CONN_STATE_WAITING) continue;
        cam_nodes[cam_count] = s_dash_nodes[i];
        memcpy(cam_macs[cam_count], s_dash_nodes[i].mac, 6);
        cam_count++;
    }
    /* 2026-09-22(사용자 지시 — "캠 연결 없어도 예전에 연결된 적 있는 캠의 Alias/사진을
     * 볼 수 있어야 함", 이어서 "두 대 중 하나만 라이브인 혼재 상황도 드롭다운에서 둘 다
     * 골라져야" 지적) — SD 사진 폴더 기준 "아는 카메라" 전부를 훑되, 이미 라이브 목록
     * (cam_macs)에 있는 MAC은 중복으로 안 넣음(known_only만 남김). 드롭다운은 라이브 +
     * known-only를 합친 목록(dd_macs).
     * 2026-09-22(사용자 지적 — 폴링 재사용 금지, "팝업 열렸을 때만 확인하면 되잖아") —
     * 이 목록은 카메라 팝업이 실제로 열려있을 때만 쓰이므로, 팝업이 닫혀있으면 SD를 아예
     * 안 건드림(5초 캐싱도 여전히 폴링이라 부적절 — 팝업 닫혀있는 동안은 호출 자체가 0) */
    uint8_t known_cam_macs[NODE_HUB_MAX_NODES][6];
    int known_cam_count_raw = 0;
    /* 2026-11-23 임시(카메라 팝업 메모리 A/B — 사용자 09-22 방법) — 1이면 SD 기록 캠 검색만 끔(한 가지 변수). 시험 뒤 지움 */
#ifndef DBG_NO_KNOWN_CAM_SCAN
#define DBG_NO_KNOWN_CAM_SCAN 0
#endif
    if (s_camera_popup && !DBG_NO_KNOWN_CAM_SCAN) {
        /* 2026-09-22(사용자 지시 — "팝업 열 때마다 말하지 않아도 측정해야되") — 팝업이
         * 열려있는 동안 이 블록은 계속 매 틱 실행됨(폴링 자체를 없앤 게 아니라 "언제"만
         * 옮긴 것 — 사용자 지적). 열려있는 매 틱마다 실제로 메모리가 또 줄어드는지 직접
         * 추적 — 계속 줄면 진짜 누수, 한 번 줄고 멈추면 일회성 비용 */
        size_t heap_before_scan = MEMDIAG_HEAP();
        known_cam_count_raw = (int)photo_storage_list_camera_macs(known_cam_macs, NODE_HUB_MAX_NODES);
        size_t heap_after_scan = MEMDIAG_HEAP();
        ESP_LOGD(TAG, "MEMDIAG camera popup open (tick): internal %u -> %u (change %d bytes)",
                 (unsigned)heap_before_scan, (unsigned)heap_after_scan,
                 (int)heap_after_scan - (int)heap_before_scan);
    }
    uint8_t dd_macs[NODE_HUB_MAX_NODES][6];
    int dd_count = 0;
    for (int i = 0; i < cam_count && dd_count < NODE_HUB_MAX_NODES; i++) {
        memcpy(dd_macs[dd_count], cam_macs[i], 6);
        dd_count++;
    }
    for (int i = 0; i < known_cam_count_raw && dd_count < NODE_HUB_MAX_NODES; i++) {
        bool already_live = false;
        for (int j = 0; j < cam_count; j++) {
            uint8_t key[6];   /* 2026-10-28(고정 자리) — 대치된 캠은 옛 캠의 사진 폴더를 씀 */
            sreg_cam_storage_mac(cam_macs[j], key);
            if (memcmp(known_cam_macs[i], key, 6) == 0) { already_live = true; break; }
        }
        if (already_live) continue;
        memcpy(dd_macs[dd_count], known_cam_macs[i], 6);
        dd_count++;
    }
    {
        MEMDIAG_BEGIN();
        rebuild_camera_dropdown_if_changed(cam_nodes, cam_count, dd_macs, dd_count);
        MEMDIAG_END(TAG, "dash: camera dropdown");
    }

    /* 2026-09-08(카메라 팝업 추출) — 주화면에 남는 "연결된 카메라" 목록, 요약판넬(s_summary_list)과
     * 완전히 같은 2단계 패턴: 구조 재생성은 dash_changed일 때만(위 요약판넬과 같은 조건 재사용),
     * 문구/신호세기는 매 틱 갱신하되 실제로 바뀔 때만 lv_label_set_text 호출 */
    MEMDIAG_BEGIN();
    if (dash_changed) {
        lv_indev_reset(NULL, s_camera_dash_list);
        lv_obj_clean(s_camera_dash_list);
        for (int i = 0; i < cam_count && i < NODE_HUB_MAX_NODES; i++) {
            lv_obj_t *row = lv_obj_create(s_camera_dash_list);
            lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
            lv_obj_set_style_border_width(row, 0, 0);
            lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
            lv_obj_set_style_pad_all(row, 0, 0);
            /* 2026-09-09(사용자 발견 — "탭 가능 영역이 딱 글씨 높이만큼이었어") — 센서
             * 목록과 동일 이유로 행 자신의 상하 패딩만 최대한 키움.
             * 2026-09-15(사용자 지시 — "카메라도 동일하게 수정") — 센서 목록과 같은 8px로 */
            lv_obj_set_style_pad_ver(row, 8, 0);
            lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
            /* 2026-09-09(사용자 재설계 — 센서 목록과 동일 원칙, "전계강도를 가장 왼쪽으로") */
            lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_pad_column(row, 8, 0);
            lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
            /* 2026-09-08(연결 기능 주화면 이관) — 탭하면 개별설정 팝업(Alias/연결끊기) */
            lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_set_user_data(row, (void *)(uintptr_t)i);
            lv_obj_add_event_cb(row, cb_camera_dash_row_clicked, LV_EVENT_CLICKED, NULL);
            /* 2026-09-09(사용자 설계 — "탭 가능한건지, 눌리긴 했는지 확인할 방법") */
            lv_obj_set_style_bg_color(row, lv_palette_main(LV_PALETTE_GREY), LV_STATE_PRESSED);
            lv_obj_set_style_bg_opa(row, LV_OPA_30, LV_STATE_PRESSED);

            lv_obj_t *signal = create_signal_widget(row);

            lv_obj_t *label = lv_label_create(row);
            lv_obj_set_flex_grow(label, 1);
            lv_obj_set_style_text_font(label, ui_font_get(UI_FONT_SIZE_18), 0);

            lv_obj_t *chevron = lv_label_create(row);
            lv_label_set_text(chevron, ">");
            lv_obj_set_style_text_font(chevron, ui_font_get(UI_FONT_SIZE_18), 0);
            lv_obj_add_style(chevron, &style_text_muted, 0);

            s_camera_dash_row_objs[i] = label;
            s_camera_dash_row_signal[i] = signal;
            memcpy(s_camera_dash_row_macs[i], cam_macs[i], 6);
            /* 2026-09-09(사용자 설계 — 센서 목록과 동일 원칙) — name은 항상 진짜 장치명(ID),
             * alias는 표시용 별도 필드 */
            strncpy(s_camera_dash_row_names[i], cam_nodes[i].name, ESP_NOW_LINK_NAME_LEN - 1);
            s_camera_dash_row_names[i][ESP_NOW_LINK_NAME_LEN - 1] = '\0';
            strncpy(s_camera_dash_row_alias[i], device_config_get_alias_display(cam_macs[i]),
                    sizeof(s_camera_dash_row_alias[i]) - 1);
            s_camera_dash_row_alias[i][sizeof(s_camera_dash_row_alias[i]) - 1] = '\0';
            s_camera_dash_row_last_text[i][0] = '\0';
        }
        s_camera_dash_row_count = (cam_count < NODE_HUB_MAX_NODES) ? cam_count : NODE_HUB_MAX_NODES;
    }
    MEMDIAG_END(TAG, "dash: camera rows");
    for (int i = 0; i < s_camera_dash_row_count; i++) {
        hub_conn_state_t st = node_hub_get_conn_state(s_camera_dash_row_macs[i]);
        char buf[96];
        const char *display_name = (s_camera_dash_row_alias[i][0] != '\0')
                                    ? s_camera_dash_row_alias[i] : s_camera_dash_row_names[i];
        /* 2026-09-18(사용자 지시 — "와이파이 기호가... 센스와 통일해") — "(Active)"/"(Paired)"
         * 텍스트 제거, 센스와 동일하게 신호 아이콘 색으로만 표현. 이어서 촬영주기(P)/Bat%/
         * AGC/AEC — 순서와 태그 전부 사용자 확정("이름 / 촬영주기 / Bat% / AGC / AEC") */
        int n = snprintf(buf, sizeof(buf), "%s", display_name);
        uint32_t capture_interval_sec = device_config_get_cam_capture_interval_sec(s_camera_dash_row_macs[i]);
        if (n > 0 && (size_t)n < sizeof(buf)) {
            char cap[24];
            format_capture_interval(cap, sizeof(cap), capture_interval_sec);
            n += snprintf(buf + n, sizeof(buf) - (size_t)n, " / %s %s", ui_str(STR_LABEL_CAPTURE_TINY), cap);
        }
        for (int j = 0; j < cam_count; j++) {
            if (memcmp(cam_macs[j], s_camera_dash_row_macs[i], 6) != 0) continue;
            /* 2026-09-08(사용자 설계 — "센서, 캠 연결을 주화면에서 하면... Summary에 있던
             * 배터리, 전계강도를 각 sensor, camera panel로 옮기고") */
            if (cam_nodes[j].has_deepsleep_stats && n > 0 && (size_t)n < sizeof(buf)) {
                char batt[24];
                format_battery_tiny(batt, sizeof(batt), cam_nodes[j].battery_pct);
                n += snprintf(buf + n, sizeof(buf) - (size_t)n, " / %s", batt);
            }
            /* 2026-10-21(사용자 지시) — 예전 "AGC"·"AEC" 태그 대신 자동 노출/색(AGC·AEC·AWB 함께)이면 Automatic, 끄면 Manual */
            if (n > 0 && (size_t)n < sizeof(buf)) {
                n += snprintf(buf + n, sizeof(buf) - (size_t)n, " / %s",
                              ui_str(device_config_get_cam_auto_image(s_camera_dash_row_macs[i]) ? STR_LABEL_IMG_AUTO_TINY : STR_LABEL_IMG_MANUAL_TINY));
            }
            /* 2026-09-18(사용자 지적 — is_active를 true로 하드코딩해서 실제 상태와 무관하게
             * 표시되던 버그) — 센스의 near_orphan 계산과 동일 패턴으로 실제 상태 반영 */
            uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            uint32_t timeout_ms = node_hub_node_timeout_ms(&cam_nodes[j]);
            uint32_t elapsed_ms = now_ms - cam_nodes[j].last_seen_ms;
            bool near_orphan = (timeout_ms > 0) && ((uint64_t)elapsed_ms * 10 >= (uint64_t)timeout_ms * 8);
            update_signal_widget(s_camera_dash_row_signal[i], cam_nodes[j].has_rssi, cam_nodes[j].rssi,
                                  st == HUB_CONN_STATE_ACTIVE, near_orphan);
            break;
        }
        if (strcmp(s_camera_dash_row_last_text[i], buf) != 0) {
            lv_label_set_text(s_camera_dash_row_objs[i], buf);
            strncpy(s_camera_dash_row_last_text[i], buf, sizeof(s_camera_dash_row_last_text[i]) - 1);
            s_camera_dash_row_last_text[i][sizeof(s_camera_dash_row_last_text[i]) - 1] = '\0';
        }
    }

    bool camera_connected  = (cam_count > 0);  /* 메인화면 "연결된 카메라" 목록 전용 — 라이브만 */
    /* 2026-09-22 — 팝업(toolbar/split_row) 표시 여부는 "지금 뭐라도 보여줄 게 있는가"
     * 기준 — 라이브 연결이든 SD 이력뿐인 known이든 상관없음. 반면 메인화면의 "연결된
     * 카메라" 목록(s_camera_dash_list)은 계속 camera_connected(라이브)만 기준으로 함.
     * 2026-09-22(사용자 지적 — "두 대 중 하나만 라이브인 상황에서 드롭다운 바뀔 때마다
     * 버튼 상태도 바뀌어야") — 선택은 이제 합쳐진 dd_macs/dd_count 기준 하나로 통일(라이브
     * 우선순위 없음, 그냥 합쳐진 목록 안에서 이전 선택 유지 시도) */
    bool camera_selectable = (dd_count > 0);
    s_camera_selectable_prev = camera_selectable;
    if (dd_count > 0) {
        int  selected_idx = 0;
        bool still_valid  = false;
        for (int i = 0; i < dd_count; i++) {
            if (s_has_selected_cam && memcmp(dd_macs[i], s_selected_cam_mac, 6) == 0) {
                still_valid  = true;
                selected_idx = i;
                break;
            }
        }
        {
            MEMDIAG_BEGIN();
            select_camera(still_valid ? dd_macs[selected_idx] : dd_macs[0]);
            MEMDIAG_END(TAG, "dash: select_camera");
        }
        lv_dropdown_set_selected(s_camera_select_dd, (uint16_t)(still_valid ? selected_idx : 0));
    } else if (s_has_selected_cam) {
        s_has_selected_cam = false;
        reset_camera_ui_state();
    }
    /* 2026-09-22(사용자 지시 — "수동촬영이 안눌리거나, 현재 카메라 없다고 알려야 하는데
     * 에러 2007이 뜨고", 이어서 "드롭다운에서 캠 바꿀 때마다 버튼 상태도 바뀌어야" 지적) —
     * camera_connected(그룹 전체 라이브 여부) 대신 "지금 선택된 그 MAC이 라이브인가"를
     * 개별 확인 — 혼재(라이브 1대+known 1대) 상황에서 드롭다운으로 known 쪽을 고르면
     * 다른 카메라가 라이브여도 버튼은 비활성화돼야 함. node_hub_get_conn_state()는
     * hub가 아예 모르는 MAC(순수 SD 이력뿐)에도 안전하게 WAITING을 반환함(find_node
     * 실패 시 ever_paired=false로 처리) — require_active_or_report()와 동일 판정 기준 */
    if (s_camera_capture_btn) {
        hub_conn_state_t cs = s_has_selected_cam ? node_hub_get_conn_state(s_selected_cam_mac) : HUB_CONN_STATE_WAITING;
        /* 2026-10-05(사용자 설계) — 색으로 언제 찍히는지 알림: 통신 중 = 파랑(바로), 연결됨·잠듦 = 초록(깨어나면),
         * 연결 안 됨 = 꺼짐 + "Not connected"(주화면 신호 색과 같은 뜻) */
        if (cs == HUB_CONN_STATE_WAITING) {
            lv_obj_add_state(s_camera_capture_btn, LV_STATE_DISABLED);
            lv_label_set_text(s_camera_capture_lbl, ui_str(STR_BTN_NOT_CONNECTED));
        } else {
            lv_obj_remove_state(s_camera_capture_btn, LV_STATE_DISABLED);
            lv_label_set_text(s_camera_capture_lbl, ui_str(STR_BTN_CAPTURE_NOW));
            lv_obj_set_style_bg_color(s_camera_capture_btn, lv_palette_main(cs == HUB_CONN_STATE_ACTIVE ? LV_PALETTE_BLUE : LV_PALETTE_GREEN), 0);
        }
    }
    if (camera_connected) {
        lv_obj_add_flag(s_camera_empty, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_camera_dash_list, LV_OBJ_FLAG_HIDDEN);
    } else {
        /* 2026-09-09(사용자 지적) — 센서 판넬과 동일 원칙: 대기중(s_camera_row_count)까지
         * 없을 때만 "없음" 표시 */
        if (s_camera_row_count == 0) lv_obj_remove_flag(s_camera_empty, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_camera_empty, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_camera_dash_list, LV_OBJ_FLAG_HIDDEN);
    }
    /* 2026-09-08(카메라 팝업 추출), 2026-09-22(camera_selectable로 기준 확장) —
     * toolbar/split_row는 팝업이 열려있을 때만 보여야 함(지금 부모가 주화면 camera_box인지
     * s_camera_popup인지로 판단) — 팝업이 열려있으면 build_camera_tab()이 이미 hidden을
     * 풀어뒀고, 닫혀있으면 팝업 쪽 표시는 의미가 없으므로 여기서는 부모가 팝업일 때만
     * hidden을 갱신(주화면에 있을 땐 무조건 숨김) */
    if (camera_selectable && s_camera_popup) {
        lv_obj_remove_flag(s_camera_content, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_camera_split_row, LV_OBJ_FLAG_HIDDEN);
    } else if (!camera_selectable) {
        lv_obj_add_flag(s_camera_content, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_camera_split_row, LV_OBJ_FLAG_HIDDEN);
    }
    /* 2026-09-28 — 팝업이 열려 있으면 이 틱에 SD 이력까지 훑었으므로 "불러오는 중"을 결과로 바꿈 */
    if (s_camera_popup && s_camera_popup_msg) {
        if (camera_selectable) {
            lv_obj_add_flag(s_camera_popup_msg, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_label_set_text(s_camera_popup_msg, ui_str(STR_CAMERA_POPUP_NONE));
            lv_obj_remove_flag(s_camera_popup_msg, LV_OBJ_FLAG_HIDDEN);
        }
    }
    /* 2026-09-22(사용자 지시로 제거) — 0대일 때 제목을 회색으로 "탭 불가" 표시하던 로직.
     * 이제 카메라 판넬도 센서 판넬처럼 연결 대수와 무관하게 항상 탭 가능해서 더 이상 필요
     * 없음(cb_camera_btn_tap 참고) */

    /* 2026-09-04 — 사진 수신 완료 반응은 매틱 폴링 대신 이벤트(on_photo_result_event,
     * photo_rx_set_ready_cb 등록)로 옮김. 지금촬영 팝업 쪽 완료 처리는 자신의 진행
     * 팝업 tick이 별도로 계속 담당(그동안 이 배경 타이머 자체가 pause_bg_timers()로
     * 멈춰있어서 이벤트와 안 겹침). 목록/삭제는 2026-09-19부터 로컬 SD 읽기라 비동기 이벤트
     * 자체가 필요 없어짐 */
}

/* 통계 탭 로그박스 갱신 — ui_log 모듈에 쌓인 스냅샷을 그대로 라벨에 채우고 항상 맨
 * 아래(최신)로 스크롤. 내용이 안 바뀌었으면 다시 안 그림(길이만 비교 — 완벽하진 않지만
 * 이 용도로는 충분) */
/* 통계 탭 로그 폭 초과 줄 처리 — LVGL의 LONG_DOT(라벨 전체 기준)이나 팝업 없이, 우리가
 * 직접 폰트 기준 픽셀폭을 재서 넘치면 끝을 잘라내고 "..."을 붙임(2026-08-22, 사용자 지시).
 * 로그가 전부 영문(ASCII)이라 UTF-8 디코딩 없이 바이트 단위로 처리 가능 — line[]은 이 파일
 * 전역에서 최대 160바이트라 cum[] 크기를 거기 맞춤 */
static void trim_to_width(char *text, const lv_font_t *font, int32_t max_width)
{
    size_t len = strlen(text);
    if (len == 0) return;

    int32_t cum[160];
    size_t n = (len < sizeof(cum) / sizeof(cum[0])) ? len : sizeof(cum) / sizeof(cum[0]) - 1;
    int32_t w = 0;
    for (size_t i = 0; i < n; i++) {
        uint32_t next = (i + 1 < n) ? (uint32_t)(unsigned char)text[i + 1] : '\0';
        w += lv_font_get_glyph_width(font, (uint32_t)(unsigned char)text[i], next);
        cum[i] = w;
    }
    if (n == len && w <= max_width) return;  /* 다 들어감 */

    int32_t dots_w = 3 * lv_font_get_glyph_width(font, '.', '.');
    size_t cut = n;
    while (cut > 0 && cum[cut - 1] + dots_w > max_width) cut--;
    text[cut] = '\0';
    strcat(text, "...");
}

/* src(줄바꿈으로 구분된 여러 줄)를 한 줄씩 trim_to_width에 넣어 dst에 재조립 — in-place로
 * 하면 줄이 짧아질 때 뒷부분을 밀어야 해서 오히려 복잡해지므로 별도 버퍼에 씀(원본
 * 누적버퍼는 안 건드림, 다음 tick에도 그대로 재사용 가능) */
static void trim_multiline_to_width(const char *src, char *dst, size_t dst_cap,
                                     const lv_font_t *font, int32_t max_width)
{
    size_t out_len = 0;
    const char *p = src;
    char line[160];
    while (*p && out_len + 1 < dst_cap) {
        const char *nl = strchr(p, '\n');
        size_t line_len = nl ? (size_t)(nl - p) : strlen(p);
        size_t copy_len = (line_len < sizeof(line) - 1) ? line_len : sizeof(line) - 1;
        memcpy(line, p, copy_len);
        line[copy_len] = '\0';

        trim_to_width(line, font, max_width);

        size_t line_out_len = strlen(line);
        size_t room = dst_cap - out_len - 1;
        if (line_out_len > room) line_out_len = room;
        memcpy(dst + out_len, line, line_out_len);
        out_len += line_out_len;
        if (out_len + 1 < dst_cap) dst[out_len++] = '\n';

        p = nl ? nl + 1 : p + strlen(p);
    }
    if (out_len > 0 && dst[out_len - 1] == '\n') out_len--;
    dst[out_len] = '\0';
}

#define LOG_BOX_SNAPSHOT_CAP 3072
static void refresh_log_box(lv_timer_t *t)
{
    (void)t;
    /* 2026-08-21 — 버퍼는 PSRAM(내부 DRAM이 빠듯함). 2026-09-27 — 원문(s_log_full)과 자른 것(s_log_disp)을 파일
     * 범위로 둠: 줄을 탭하면 원문을 토스트로(cb_log_label_tap) */
    static size_t last_len = 0;
    if (!s_log_full) {
        s_log_full = heap_caps_malloc(LOG_VIEW_CAP, MALLOC_CAP_SPIRAM);
        s_log_disp = heap_caps_malloc(LOG_VIEW_CAP, MALLOC_CAP_SPIRAM);
        if (!s_log_full || !s_log_disp) return;
    }

    ui_log_get_snapshot(s_log_full, LOG_BOX_SNAPSHOT_CAP);
    size_t len = strlen(s_log_full);
    if (len == last_len) return;
    last_len = len;

    int32_t max_w = lv_obj_get_content_width(s_log_container);
    trim_multiline_to_width(s_log_full, s_log_disp, LOG_VIEW_CAP, &lv_font_montserrat_18, max_w);

    lv_label_set_text(s_log_label, s_log_disp);
    lv_obj_scroll_to_y(s_log_container, LV_COORD_MAX, LV_ANIM_OFF);
}

/* 2026-09-27(사용자 설계) — 로그 줄 탭 → 원문 토스트. 탭한 좌표가 라벨의 몇 번째 글자인지(lv_label_get_letter_on)로
 * 화면 줄 번호를 구하고, 같은 번호의 원문 줄을 띄움(자른 것과 원문은 줄 수가 같음 — trim_multiline_to_width) */
static void show_log_line_toast(lv_obj_t *label, const char *full)
{
    lv_indev_t *indev = lv_indev_active();
    if (!indev || !label || !full) return;
    lv_point_t p;
    lv_indev_get_point(indev, &p);
    lv_area_t a;
    lv_obj_get_coords(label, &a);
    lv_point_t rel = { p.x - a.x1, p.y - a.y1 };
    uint32_t ch = lv_label_get_letter_on(label, &rel, false);
    const char *txt = lv_label_get_text(label);
    uint32_t line = 0;
    for (uint32_t i = 0; txt[i] && i < ch; i++) if (txt[i] == '\n') line++;
    const char *q = full;
    for (uint32_t i = 0; i < line && q; i++) {
        q = strchr(q, '\n');
        if (q) q++;
    }
    if (!q || !*q) return;
    const char *end = strchr(q, '\n');
    size_t n = end ? (size_t)(end - q) : strlen(q);
    char buf[192];
    if (n >= sizeof(buf)) n = sizeof(buf) - 1;
    memcpy(buf, q, n);
    buf[n] = '\0';
    show_toast(buf, lv_palette_darken(LV_PALETTE_GREY, 3));
}

static void cb_log_label_tap(lv_event_t *e)
{
    (void)e;
    show_log_line_toast(s_log_label, s_log_full);
}

static void cb_dev_log_label_tap(lv_event_t *e)
{
    (void)e;
    show_log_line_toast(s_dev_log_label, s_dev_log_full);
}

/* 2026-08-10, 사용자 지시 — 값을 읽는 동안 로그가 계속 밀리면 불편하니 일시멈춤 단추(개발 로그 판넬로 이어받음).
 * 타이머 자체를 pause/resume — 멈춰있는 동안 화면만 멈추고, 줄은 dev_log에 계속 쌓임 */
static void cb_dev_log_pause_toggle(lv_event_t *e)
{
    (void)e;
    s_dev_log_paused = !s_dev_log_paused;
    if (s_dev_log_paused) {
        if (s_dev_panel_timer) lv_timer_pause(s_dev_panel_timer);
        lv_label_set_text(s_dev_log_pause_lbl, ui_str(STR_BTN_RESUME));
    } else {
        s_dev_log_last_seq = UINT32_MAX;  /* 재개하면 바로 다시 그림 */
        if (s_dev_panel_timer) lv_timer_resume(s_dev_panel_timer);
        lv_label_set_text(s_dev_log_pause_lbl, ui_str(STR_BTN_PAUSE));
    }
}

/* 2026-09-27 — 개발 로그 판넬 갱신: dev_log에 새 줄이 있거나 보기 설정이 바뀌었을 때만 다시 거름 */
static void refresh_dev_panel(lv_timer_t *t)
{
    (void)t;
    if (!s_dev_log_label) return;
    uint32_t seq = dev_log_seq();
    if (seq == s_dev_log_last_seq) return;
    s_dev_log_last_seq = seq;
    if (!s_dev_log_full) {
        s_dev_log_full = heap_caps_malloc(LOG_VIEW_CAP, MALLOC_CAP_SPIRAM);
        s_dev_log_disp = heap_caps_malloc(LOG_VIEW_CAP, MALLOC_CAP_SPIRAM);
        if (!s_dev_log_full || !s_dev_log_disp) return;
    }
    dev_log_render(s_dev_log_full, LOG_VIEW_CAP);
    int32_t max_w = lv_obj_get_content_width(s_dev_list);
    trim_multiline_to_width(s_dev_log_full, s_dev_log_disp, LOG_VIEW_CAP, &lv_font_montserrat_18, max_w);
    lv_label_set_text(s_dev_log_label, s_dev_log_disp);
    lv_obj_scroll_to_y(s_dev_list, LV_COORD_MAX, LV_ANIM_OFF);
}

/* 저장 문턱보다 낮은 레벨(쌓이지 않음)의 보기 체크박스는 비활성 */
static void update_dev_lvl_cb_enabled(void)
{
    uint8_t save = dev_log_get_save_level();
    for (int l = DEV_LOG_LVL_E; l <= DEV_LOG_LVL_D; l++) {
        if (!s_dev_lvl_cb[l]) continue;
        if (l <= save) lv_obj_remove_state(s_dev_lvl_cb[l], LV_STATE_DISABLED);
        else lv_obj_add_state(s_dev_lvl_cb[l], LV_STATE_DISABLED);
    }
}

static void cb_dev_save_changed(lv_event_t *e)
{
    (void)e;
    dev_log_set_save_level((uint8_t)(lv_dropdown_get_selected(s_dev_save_dd) + DEV_LOG_LVL_E));
    update_dev_lvl_cb_enabled();
}

static void cb_dev_lvl_cb_changed(lv_event_t *e)
{
    (void)e;
    uint8_t mask = 0;
    for (int l = DEV_LOG_LVL_E; l <= DEV_LOG_LVL_D; l++) {
        if (s_dev_lvl_cb[l] && lv_obj_has_state(s_dev_lvl_cb[l], LV_STATE_CHECKED)) mask |= DEV_LOG_MASK(l);
    }
    dev_log_set_view_mask(mask);
}

static void cb_dev_tag_changed(lv_event_t *e)
{
    (void)e;
    dev_log_set_tag_filter((uint8_t)lv_dropdown_get_selected(s_dev_tag_dd));
}

/* 그룹박스 하나 생성 — 제목 라벨을 넣고 box 자체를 반환. 내용물은 호출부가 box의 직접
 * 자식으로 채움 — 여러 개를 가로로 나열해야 하면(예: 제어기 박스의 라벨+버튼) 호출부가
 * 자기 필요에 맞는 row 컨테이너를 직접 만들어서 넣을 것(예전처럼 여기서 자동으로 빈
 * content 래퍼를 만들어주지 않음 — 자식이 하나뿐인 박스엔 그 래퍼가 불필요했음) */
static lv_obj_t *create_group_box(lv_obj_t *parent, ui_str_id_t title_id)
{
    lv_obj_t *box = lv_obj_create(parent);
    lv_obj_set_size(box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(box, LV_FLEX_FLOW_COLUMN);
    /* create_dashboard_panel과 같은 이유(2026-08-09) — 위쪽 inner padding만 2px 축소,
     * row-to-row gap은 기본값(11px)에서 10px로 명시 지정 */
    lv_obj_set_style_pad_top(box, 18, 0);
    lv_obj_set_style_pad_row(box, 10, 0);

    lv_obj_t *title = lv_label_create(box);
    lv_label_set_text(title, ui_str(title_id));
    lv_obj_set_style_text_font(title, ui_font_get(UI_FONT_SIZE_18), 0);
    s_group_title[title_id - STR_GROUP_CNTL] = title;

    return box;
}

/* 2026-09-07(사용자 지시 — "레이블-값/드랍다운-버튼 형태를 레이블-공백-우정렬 값/드랍다운
 * 버튼 형식으로 통일") — SPACE_BETWEEN에 자식 3개(라벨/드롭다운/버튼)를 그대로 두면
 * 드롭다운이 가운데 애매한 자리에 뜸(개괄 판넬 헤더에서 먼저 발견된 문제와 동일). 드롭다운
 * (or 값 라벨)+버튼을 하나의 우측 묶음으로 만들어 라벨-공백-묶음 2분할이 되게 함 */
/* 2026-09-08(사용자 지시 — "지금 단추가 다 라운드스퀘어잖아... 직사각형 짙은 회색배경에
 * 흰글씨였어") — 다른 버튼(둥근모서리)과 구분되는 "역상" 눌림 표시. 시간/네트워크/센서·
 * 카메라판넬 제목 전부 이 스타일 공유 — CLICKABLE+event_cb는 호출부가 각자 따로 붙임 */
static void style_inverted_control(lv_obj_t *label)
{
    lv_obj_set_style_bg_color(label, lv_palette_darken(LV_PALETTE_GREY, 3), 0);
    lv_obj_set_style_bg_opa(label, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_obj_set_style_radius(label, 0, 0);
    lv_obj_set_style_pad_hor(label, 8, 0);
    lv_obj_set_style_pad_ver(label, 4, 0);
}

/* 가변폭드랍다운("가변드", 2026-09-17 사용자 작명) — lv_dropdown 기본폭(.width_def=
 * LV_DPI_DEF, 130px 고정, 옵션 텍스트와 무관, feedback_lvgl_dropdown_default_width 메모리)
 * 때문에 글씨가 길면 화살표와 겹치는 실수가 반복돼서 만든 공통 함수. 사용자 지시대로
 * "옵션 중 가장 긴 텍스트 폭 + 아래 화살표 크기 + 스페이스 한 칸"으로 폭을 정확히 맞춤
 * (좌우 패딩/테두리는 위젯이 실제로 그리는 데 필요한 값이라 별도로 더함 — 없으면 글자가
 * 테두리에 붙어버림). options는 lv_dropdown_set_options()에 준 것과 같은 "\n" 구분 문자열,
 * 폰트가 이미 적용된 뒤(lv_obj_set_style_text_font) 호출해야 정확함 */
static void ui_dropdown_apply_variable_width(lv_obj_t *dd, const char *options)
{
    const lv_font_t *font = lv_obj_get_style_text_font(dd, LV_PART_MAIN);

    int32_t max_text_w = 0;
    const char *p = options;
    while (*p) {
        const char *nl = strchr(p, '\n');
        size_t len = nl ? (size_t)(nl - p) : strlen(p);
        char line[64];
        if (len >= sizeof(line)) len = sizeof(line) - 1;
        memcpy(line, p, len);
        line[len] = '\0';
        lv_point_t sz;
        lv_text_get_size(&sz, line, font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
        if (sz.x > max_text_w) max_text_w = sz.x;
        p += (nl ? len + 1 : len);
    }

    lv_point_t arrow_sz;
    lv_text_get_size(&arrow_sz, LV_SYMBOL_DOWN, font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
    lv_point_t space_sz;
    lv_text_get_size(&space_sz, " ", font, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);

    int32_t pad_l = lv_obj_get_style_pad_left(dd, LV_PART_MAIN);
    int32_t pad_r = lv_obj_get_style_pad_right(dd, LV_PART_MAIN);
    int32_t border = lv_obj_get_style_border_width(dd, LV_PART_MAIN) * 2;

    lv_obj_set_width(dd, max_text_w + arrow_sz.x + space_sz.x + pad_l + pad_r + border);
}

static lv_obj_t *create_row_right_cluster(lv_obj_t *row)
{
    lv_obj_t *cluster = lv_obj_create(row);
    lv_obj_set_size(cluster, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(cluster, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cluster, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(cluster, 0, 0);
    lv_obj_set_style_pad_column(cluster, 8, 0);
    lv_obj_set_style_border_width(cluster, 0, 0);
    return cluster;
}

/* 2026-09-08(재설계 — 상단바 시각/네트워크 컨트롤 분리) — 예전엔 s_clock_label 하나에
 * "HH:MM:SS - CH3"처럼 합쳐서 찍었는데, 이제 시각 컨트롤과 네트워크 컨트롤이 각자 탭
 * 가능한 별도 위젯이라 텍스트도 분리 */
static void refresh_clock(lv_timer_t *t)
{
    (void)t;
    time_t now = time(NULL);
    struct tm tm_buf;
    localtime_r(&now, &tm_buf);
    char time_buf[12];
    strftime(time_buf, sizeof(time_buf), "%H:%M:%S", &tm_buf);
    if (s_time_ctrl_label) lv_label_set_text(s_time_ctrl_label, time_buf);
    pin_face_refresh_clock();   /* 2026-11-23 — 잠금 화면 시각 */

    if (s_network_ctrl_label) {
        char net_buf[48];
        bool ap_mode = device_config_get_wifi_ap_mode();
        /* 2026-08-30(사용자 지시) — STA 모드에서 부팅 후 25초간 저장된 AP를 한 번도 못
         * 찾았으면, 계속 재시도 중임을 위장하지 말고 "AP 없음"을 명시. "찾기"로 수동
         * 연결하면 wifi_sta_boot_giveup()이 자동으로 false가 되어 원래 표시로 복귀 */
        if (!ap_mode && wifi_sta_boot_giveup()) {
            snprintf(net_buf, sizeof(net_buf), "STA - %s", ui_str(STR_STATUS_NO_AP));
        } else if (ap_mode) {
            /* 2026-09-08(사용자 지시 — "AP라면 SSID가 뭔지도 표기") */
            snprintf(net_buf, sizeof(net_buf), "AP - %s CH%u", wifi_sta_get_ap_ssid(),
                     (unsigned)wifi_sta_get_channel());
        } else if (wifi_sta_get_own_ip_str()[0] == '\0') {
            /* 2026-10-05(사용자 지시) — 저장된 SSID가 아니라 실제 상태: IP가 없으면(끊김·재연결 중) "No connection".
             * 예전엔 끊겨 있어도 SSID를 그대로 보여 줘서 연결된 것처럼 보였음(10-05 2.4G 끔 시험) */
            snprintf(net_buf, sizeof(net_buf), "STA - %s", ui_str(STR_STATUS_NO_CONNECTION));
        } else {
            /* 2026-09-08(사용자 지시 — "자리가 충분하면 SSID도") — 채널도 계속 같이 표기
             * (2026-08-02 지시: 공유기 자동채널선택 변경을 알아채기 위함, 계속 유효) */
            snprintf(net_buf, sizeof(net_buf), "STA - %s CH%u", wifi_sta_get_active_ssid(),
                     (unsigned)wifi_sta_get_channel());
        }
        lv_label_set_text(s_network_ctrl_label, net_buf);
    }

    /* 설정탭 시각설정 행의 현재값 표시 — 설정 팝업이 안 열려있으면 NULL */
    if (s_time_value_label) {
        char date_buf[20];
        strftime(date_buf, sizeof(date_buf), "%Y-%m-%d %H:%M", &tm_buf);
        lv_label_set_text(s_time_value_label, date_buf);
    }
}

/* ════════════════════════════════════════════════════════════
 * 수동 시각설정 팝업(2026-08-09) — 연/월/일/시/분 드롭다운 5개 + 확인/취소.
 * RTC 부팅 시딩 버그(assets_root/time_sync.txt가 8/1에 박제된 채 안 갱신되던 문제,
 * [[project-cntl-rtc-and-unified-sleep-plan]]) 수정에 이어지는 항목 — 그 자동 경로가
 * 실패하거나 device가 오래 꺼져있던 경우를 위한 최종 수동 보정 수단.
 * ════════════════════════════════════════════════════════════ */
#define SETTIME_YEAR_SPAN_BEFORE 2   /* 드롭다운 연도 범위: (지금해-2) ~ (지금해+8) */
#define SETTIME_YEAR_SPAN_AFTER  8

/* count개, start부터 fmt(예: "%04d"/"%02d") 형식으로 개행-구분 옵션 문자열을 만듦
 * (연/월/일/시/분 드롭다운 공용) — 정적 문자열로 하드코딩하면 연도 목록이 시간이 지나며
 * 낡는 문제가 있어서(이번에 고친 time_sync.txt 버그와 같은 종류) 매번 현재 연도 기준으로
 * 생성함 */
static void build_numeric_options(char *out, size_t out_cap, int start, int count, const char *fmt)
{
    size_t pos = 0;
    for (int i = 0; i < count; i++) {
        int room = (int)(out_cap - pos);
        if (room <= 0) break;
        int written = snprintf(out + pos, (size_t)room, "%s", (i == 0) ? "" : "\n");
        pos += (size_t)written;
        room = (int)(out_cap - pos);
        if (room <= 0) break;
        written = snprintf(out + pos, (size_t)room, fmt, start + i);
        pos += (size_t)written;
    }
}

typedef struct {
    lv_obj_t *year_dd;
    lv_obj_t *month_dd;
    lv_obj_t *day_dd;
    lv_obj_t *hour_dd;
    lv_obj_t *min_dd;
    int       year_base;
} settime_popup_state_t;

static settime_popup_state_t s_settime_state;
/* 2026-09-08(사용자 지시 — "시간설정 팝업... 이것도 전화면으로") — create_modal() 대신
 * 전체화면 셸이라 부모 체인 워크(cb_modal_close)를 못 씀, 직접 삭제 */
static void cb_settime_confirm(lv_event_t *e)
{
    settime_popup_state_t *st = &s_settime_state;
    int year  = st->year_base + (int)lv_dropdown_get_selected(st->year_dd);
    int month = 1 + (int)lv_dropdown_get_selected(st->month_dd);
    int day   = 1 + (int)lv_dropdown_get_selected(st->day_dd);
    int hour  = (int)lv_dropdown_get_selected(st->hour_dd);
    int min   = (int)lv_dropdown_get_selected(st->min_dd);

    esp_err_t err = rtc_sync_set_datetime(year, month, day, hour, min, 0);
    if (err != ESP_OK) {
        ui_log_add_err(UI_ERR_RTC_SET_FAILED, "RTC time set failed: %s", esp_err_to_name(err));
    }
    refresh_clock(NULL);  /* 로고부제 + 이 행의 표시값을 새 시각으로 즉시 갱신(다음 1초 tick까지 안 기다림) */
    cb_modal_close(e);
}

/* 팝업 안에 [라벨][드롭다운] 한 쌍을 만드는 헬퍼 — 연/월/일/시/분 다섯 번 반복돼서 공통화.
 * 2026-09-18(사용자 지시) — 하드코딩 폭 대신 가변폭(ui_dropdown_apply_variable_width) */
static lv_obj_t *add_settime_dropdown(lv_obj_t *row, int start, int count, const char *fmt,
                                       int selected)
{
    char options[256];
    build_numeric_options(options, sizeof(options), start, count, fmt);

    lv_obj_t *dd = lv_dropdown_create(row);
    lv_obj_set_style_text_font(dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_dropdown_set_options(dd, options);
    lv_dropdown_set_selected(dd, (uint16_t)selected);
    ui_dropdown_apply_variable_width(dd, options);
    /* 2026-09-07(사용자 지시 — "위아래 패딩을 반으로") — 기본테마 pad_small(14px 상하좌우)
     * 중 상하만 절반(7px)으로, 좌우는 그대로 */
    lv_obj_set_style_pad_ver(dd, 7, 0);
    return dd;
}

/* 2026-09-18(사용자 지시 — "전화면 팝업일 필요가 없다") — WiFi 비밀번호/값 롤러와 동일한
 * 작은 create_modal() 기반 "설정" 팝업으로 전환(예전엔 전체화면+확인버튼이 닫기까지 겸해서
 * 유일하게 어색했음). Cancel-OK 버튼으로 통일, 닫기는 이제 create_modal() 패밀리 표준대로
 * 버튼으로만(전용 X/static 핸들 불필요) */
static void show_settime_popup(void)
{
    time_t now = time(NULL);
    struct tm tm_buf;
    localtime_r(&now, &tm_buf);
    int cur_year = tm_buf.tm_year + 1900;

    settime_popup_state_t *st = &s_settime_state;
    st->year_base = cur_year - SETTIME_YEAR_SPAN_BEFORE;
    int year_count = SETTIME_YEAR_SPAN_BEFORE + SETTIME_YEAR_SPAN_AFTER + 1;

    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_SETTING, MODAL_KIND_NORMAL);

    lv_obj_t *picker_row = lv_obj_create(box);
    lv_obj_set_size(picker_row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(picker_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(picker_row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(picker_row, 0, 0);
    lv_obj_set_style_pad_column(picker_row, 4, 0);
    lv_obj_align(picker_row, LV_ALIGN_CENTER, 0, 0);

    st->year_dd  = add_settime_dropdown(picker_row, st->year_base, year_count, "%04d",
                                         cur_year - st->year_base);
    st->month_dd = add_settime_dropdown(picker_row, 1, 12, "%02d", tm_buf.tm_mon);
    st->day_dd   = add_settime_dropdown(picker_row, 1, 31, "%02d", tm_buf.tm_mday - 1);

    lv_obj_t *sep = lv_label_create(picker_row);
    lv_label_set_text(sep, " ");

    st->hour_dd  = add_settime_dropdown(picker_row, 0, 24, "%02d", tm_buf.tm_hour);
    st->min_dd   = add_settime_dropdown(picker_row, 0, 60, "%02d", tm_buf.tm_min);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_modal_close, NULL);
    add_modal_button(btn_row, STR_BTN_CONFIRM, cb_settime_confirm, NULL);
}

static void cb_settime_btn(lv_event_t *e)
{
    (void)e;
    show_settime_popup();
}

/* 소프트 재시작 — 물리적으로 전원을 뽑지 않고도 복구할 수 있게(2026-08-01, 사용자 요청).
 * 확인 팝업 거쳐서 esp_restart() */
static void cb_restart_confirmed(void *ctx)
{
    (void)ctx;
    esp_restart();
}

static void cb_restart_btn(lv_event_t *e)
{
    (void)e;
    show_confirm_popup(ui_str(STR_MSG_RESTART_CONFIRM), MODAL_KIND_WARNING, cb_restart_confirmed, NULL);
}

/* ════════════════════════════════════════════════════════════
 * 네트워크(WiFi) 설정 — 독립(AP)/종속(STA) 전환 + "찾기"(STA SSID 스캔/선택/비밀번호입력)
 * (2026-08-29) 모드 전환도, WiFi 연결정보 변경도 둘 다 부팅 시 한 번만 적용되는 구조
 * (node_hub.c의 wifi_bringup 참고)라, 저장 후엔 항상 재시작 확인 팝업(show_confirm_popup
 * 재사용)으로 마무리 — 살아있는 상태에서 esp_wifi 모드를 핫스왑하는 위험/복잡도를 피함
 * ════════════════════════════════════════════════════════════ */
static void cb_network_mode_restart_confirmed(void *ctx)
{
    bool new_ap_mode = (bool)(uintptr_t)ctx;
    device_config_set_wifi_ap_mode(new_ap_mode);
    esp_restart();
}

/* 2026-08-29 버그수정(사용자 리포트) — 취소를 누르면 드롭다운 표시를 실제 저장된 값으로
 * 되돌려야 함. 공용 show_confirm_popup()은 취소 버튼에 cb_modal_close만 고정으로 붙어있어서
 * (다른 여러 확인팝업이 같이 쓰는 함수라 시그니처를 못 바꿈) 이 행만 전용 팝업을 따로 둠 */
static void cb_network_mode_cancel(lv_event_t *e)
{
    lv_dropdown_set_selected(s_network_mode_dd, device_config_get_wifi_ap_mode() ? 0 : 1);
    cb_modal_close(e);
}

static void show_network_mode_confirm_popup(bool new_ap_mode)
{
    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_WARNING, MODAL_KIND_WARNING);

    lv_obj_t *msg = lv_label_create(box);
    lv_label_set_text(msg, ui_str(STR_MSG_NETWORK_MODE_RESTART_CONFIRM));
    lv_obj_set_width(msg, LV_PCT(100));
    lv_label_set_long_mode(msg, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(msg, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_NO, cb_network_mode_cancel, NULL);
    add_modal_button(btn_row, STR_BTN_YES, cb_confirm_yes_trampoline, &s_confirm_state);

    s_confirm_state.fn  = cb_network_mode_restart_confirmed;
    s_confirm_state.ctx = (void *)(uintptr_t)new_ap_mode;
}

static void cb_network_mode_changed(lv_event_t *e)
{
    lv_obj_t *dd = lv_event_get_target(e);
    uint16_t sel = lv_dropdown_get_selected(dd);
    bool new_ap_mode = (sel == 0);  /* 0=독립(AP), 1=종속(STA) — 드롭다운 옵션 순서와 일치 */
    bool cur_ap_mode = device_config_get_wifi_ap_mode();
    ESP_LOGD(TAG, "net_mode_dd changed: sel=%u new_ap=%d cur_ap=%d", (unsigned)sel, (int)new_ap_mode, (int)cur_ap_mode);
    if (new_ap_mode == cur_ap_mode) return;  /* 실제로 바뀐 게 없으면 팝업 안 띄움 */
    show_network_mode_confirm_popup(new_ap_mode);
}

/* 2026-08-29 재설계(사용자 지시) — 스캔목록 팝업과 비밀번호입력 팝업을 하나의 박스 안에서
 * 내용만 바꾸던 방식에서, 목록 위에 비밀번호 팝업이 "추가로" 스택되는 2단 팝업 구조로 변경 */
static lv_obj_t *s_wifi_status_lbl  = NULL;  /* 스캔 팝업 상단 "연결됨: X" / "아직 없음" */
static lv_obj_t *s_wifi_list        = NULL;  /* 스캔 결과 리스트(스캔 팝업 소속) */
static lv_obj_t *s_wifi_scan_popup  = NULL;  /* 2026-09-08 — 전체화면 전환, 팝업 루트 직접 참조용 */
static lv_obj_t *s_wifi_keyboard    = NULL;
static lv_obj_t *s_wifi_password_ta = NULL;
static lv_obj_t *s_wifi_pw_box         = NULL;  /* 비밀번호 팝업 자체(비동기 콜백에서 닫을 때 필요) */
static lv_obj_t *s_wifi_connect_btn    = NULL;  /* "연결" 버튼(시도 중엔 비활성화) */
static char      s_wifi_test_password[65] = "";
#define WIFI_SCAN_MAX_RESULTS 16
/* 2026-08-29(사용자 지시: "PSRAM도 몰아 넣어") — 내부 RAM 12K->1.7K 급감 대응. 둘 다
 * 스캔 팝업이 열릴 때(cb_network_find_btn) 최초 1회 PSRAM에 할당, 이후 재사용 */
static char (*s_wifi_scan_ssids)[33] = NULL;
static wifi_ap_record_t *s_wifi_scan_records = NULL;
static int  s_wifi_scan_count = 0;
static char s_wifi_selected_ssid[33] = "";

/* 2026-09-09(사용자 지적) — refresh_network_right_zone()와 동일 이유로 device_config_get_sta_ssid()
 * 게이트 제거, 실제 연결 여부(ip 유무)만으로 판단 */
static void update_wifi_status_label(void)
{
    if (!s_wifi_status_lbl) return;
    const char *ip = wifi_sta_get_own_ip_str();
    if (ip[0] != '\0') {
        lv_label_set_text_fmt(s_wifi_status_lbl, "%s: %s", ui_str(STR_STATUS_CONNECTED),
                               wifi_sta_get_active_ssid());
    } else {
        lv_label_set_text(s_wifi_status_lbl, ui_str(STR_STATUS_NOT_CONNECTED));
    }
}

static void cb_wifi_scan_popup_close(lv_event_t *e)
{
    (void)e;
    wifi_sta_set_reconnect_paused(false);
    s_wifi_status_lbl = NULL;
    s_wifi_list = NULL;
    lv_obj_delete(s_wifi_scan_popup);
    s_wifi_scan_popup = NULL;
}

/* 비밀번호 팝업(+ 그 아래 스캔목록 팝업까지) 정리 — 저장하든 취소든 성공/실패든 공통으로
 * 필요한 부분. s_wifi_pw_box를 직접 참조하므로 버튼/이벤트 없이도(비동기 콜백에서도) 호출
 * 가능(2026-08-29 — 실시간 접속 시도 결과가 node_hub.c의 이벤트 콜백에서 비동기로
 * 오는데, 그땐 클릭 이벤트가 없어서 예전처럼 버튼에서 부모를 거슬러 올라갈 수 없었음) */
static void close_wifi_popups(void)
{
    wifi_sta_set_reconnect_paused(false);
    if (s_wifi_keyboard) { lv_obj_delete(s_wifi_keyboard); s_wifi_keyboard = NULL; }
    s_wifi_password_ta = NULL;

    if (s_wifi_pw_box) {
        lv_obj_delete(lv_obj_get_parent(s_wifi_pw_box));  /* box -> overlay */
        s_wifi_pw_box = NULL;
        s_wifi_connect_btn = NULL;
    }

    /* 그 아래 스캔목록 팝업도 같이 닫기 — 목적을 이뤘으니(연결 성공이든 취소든) 목록까지
     * 볼 이유가 없음 */
    if (s_wifi_list) {
        lv_obj_delete(s_wifi_scan_popup);
        s_wifi_scan_popup = NULL;
        s_wifi_list = NULL;
        s_wifi_status_lbl = NULL;
    }
    resume_bg_timers();  /* pause_bg_timers는 idempotent(lv_timer_pause 반복 호출 안전)라 1번이면 충분 */
}

static void cb_wifi_pw_popup_close(lv_event_t *e)
{
    (void)e;
    close_wifi_popups();
}

/* 2026-08-29(사용자 설계: "AP 찾고 선택하고 접속하는 과정은 재시작 안 함") — node_hub.c의
 * wifi_sta_test_connect() 결과 콜백. WiFi 이벤트 태스크에서 비동기로 불리므로
 * LVGL 조작 전체를 esp_lv_adapter_lock()으로 감싸야 함(wifi_scan_event_handler와 같은
 * 이유로 겪었던 화면깨짐 버그를 여기서 처음부터 피함) */
static void wifi_test_result_async_cb(void *user_data)
{
    bool success = (bool)(uintptr_t)user_data;
    /* 2026-08-29 — lv_async_call()의 콜백은 LVGL 자신의 태스크에서 정상 처리 흐름의
     * 일부로 실행되므로(esp_lvgl_adapter가 내부적으로 lv_timer_handler()를 도는 그
     * 태스크) 여기선 esp_lv_adapter_lock() 불필요 — 아래 cb_wifi_test_connect_result의
     * 주석 참고 */
    if (success) {
        /* TEMP TEST 2026-08-29 — 비번 저장 복원, 크래시 재현 시 정확히 뭘 저장하려던
         * 순간이었는지 캡처에 남기기 위한 직전 로그 */
        /* 2026-09-27(로그 정리) — 비밀번호 평문은 찍지 않음(길이만) */
        ESP_LOGD(TAG, "WiFi password save attempt: SSID=[%s] PW len=%d",
                 s_wifi_selected_ssid, (int)strlen(s_wifi_test_password));
        device_config_set_sta_credentials(s_wifi_selected_ssid, s_wifi_test_password);
        close_wifi_popups();
        refresh_network_right_zone();  /* 2026-08-29 버그수정(사용자 리포트: "연결됐는데 상단은
                                           계속 찾기로 표시") — 언어전환/모드전환/부팅 때만 갱신되고
                                           연결 성공 직후엔 안 불렸음 */
        show_toast(ui_str(STR_STATUS_CONNECTED), lv_palette_main(LV_PALETTE_GREEN));
    } else if (s_wifi_connect_btn) {  /* 팝업이 그새 닫혔으면(사용자가 취소) 무시 */
        lv_obj_clear_state(s_wifi_connect_btn, LV_STATE_DISABLED);
        lv_label_set_text(lv_obj_get_child(s_wifi_connect_btn, 0), ui_str(STR_BTN_CONNECT));
        show_toast(ui_str(STR_MSG_WIFI_CONNECT_FAILED), lv_palette_main(LV_PALETTE_RED));
    }
}

/* 2026-08-29(사용자 지시: "토스트로 뭐하는지 단계마다 나오게") — DISCONNECTING/CONNECTING
 * 단계 전환을 토스트로 보여줌. wifi_test_result_async_cb와 같은 이유로 lv_async_call() 필요 */
static void wifi_test_stage_async_cb(void *user_data)
{
    wifi_sta_test_stage_t stage = (wifi_sta_test_stage_t)(uintptr_t)user_data;
    if (stage == STA_TEST_STAGE_DISCONNECTING) {
        show_toast(ui_str(STR_MSG_WIFI_STAGE_DISCONNECTING), lv_palette_main(LV_PALETTE_BLUE));
    } else {
        show_toast(ui_str(STR_MSG_WIFI_STAGE_AUTHENTICATING), lv_palette_main(LV_PALETTE_BLUE));
    }
}

static void cb_wifi_test_connect_stage(wifi_sta_test_stage_t stage, void *ctx)
{
    (void)ctx;
    ui_post(wifi_test_stage_async_cb, (void *)(uintptr_t)stage);
}

static void cb_wifi_test_connect_result(bool success, void *ctx)
{
    (void)ctx;
    /* 2026-08-29 버그수정(사용자 리포트: 옳은 비번으로 바로 연결 성공 시 크래시+리셋) —
     * 실기 크래시 로그로 "sys_evt 태스크 스택오버플로우" 확인됨. 원인: 이 콜백이 WiFi
     * 이벤트 태스크(2304바이트, 좁음) 안에서 곧바로 device_config_save()(784바이트
     * 구조체를 스택에 만들고 파일 I/O까지 함) + 팝업 삭제(LVGL 오브젝트 트리 정리) +
     * 토스트 생성을 전부 동기 실행하고 있었음 — 그 좁은 스택엔 너무 많은 일.
     * lv_async_call()로 실제 작업을 LVGL 자신의 태스크(별도의, 더 넉넉한 스택)로 미루고
     * 여기선 예약만 하고 바로 리턴 — WiFi 이벤트 태스크 스택 사용량을 최소화함.
     * (sys_evt 태스크 스택 자체도 2304->6144로 확대했지만, 애초에 이 무거운 작업을
     * 그 태스크에서 안 하는 게 더 근본적인 수정) */
    ui_post(wifi_test_result_async_cb, (void *)(uintptr_t)success);
}

static void cb_wifi_connect_btn(lv_event_t *e)
{
    (void)e;
    strncpy(s_wifi_test_password, lv_textarea_get_text(s_wifi_password_ta), sizeof(s_wifi_test_password) - 1);
    s_wifi_test_password[sizeof(s_wifi_test_password) - 1] = '\0';
    /* TEMP TEST 2026-08-29 — 키보드로 입력한 값이 실제로 그대로 캡처되는지 비교용. 원복할 것 */
    /* 2026-09-27(로그 정리) — 비밀번호 평문은 찍지 않음(길이만) */
    ESP_LOGD(TAG, "WiFi test connect values: SSID=[%s] PW len=%d",
             s_wifi_selected_ssid, (int)strlen(s_wifi_test_password));

    /* 2026-08-29 버그수정(사용자 리포트: "이미 연결된 AP를 선택해도 재시작한다는데") —
     * 저장된 값과 완전히 동일한 SSID+비밀번호면 실제로 바뀐 게 없으니 접속 시도 없이
     * 그냥 팝업만 닫음 */
    if (strcmp(s_wifi_selected_ssid, device_config_get_sta_ssid()) == 0 &&
        strcmp(s_wifi_test_password, device_config_get_sta_password()) == 0) {
        close_wifi_popups();
        refresh_network_right_zone();  /* 2026-08-29 버그수정 — 이 단축 경로도 팝업을 닫으므로
                                           성공 경로와 동일하게 상단 표시를 갱신해야 함 */
        return;
    }

    /* 2026-08-29(사용자 지적: 별도 "text" 상태 레이블 대신 버튼 캡션 자체를 상태로 씀) */
    lv_obj_add_state(s_wifi_connect_btn, LV_STATE_DISABLED);
    lv_label_set_text(lv_obj_get_child(s_wifi_connect_btn, 0), ui_str(STR_MSG_WIFI_CONNECTING));

    wifi_sta_test_connect(s_wifi_selected_ssid, s_wifi_test_password,
                                  cb_wifi_test_connect_result, cb_wifi_test_connect_stage, NULL);
}

static void cb_wifi_keyboard_hide(lv_event_t *e)
{
    (void)e;
    lv_obj_add_flag(s_wifi_keyboard, LV_OBJ_FLAG_HIDDEN);
}

/* 2026-08-29(사용자 지시: "비번 보기 기능이 있으면 좋겠음") */
static void cb_wifi_toggle_password_visibility(lv_event_t *e)
{
    lv_obj_t *btn = lv_event_get_target(e);
    bool was_masked = lv_textarea_get_password_mode(s_wifi_password_ta);
    lv_textarea_set_password_mode(s_wifi_password_ta, !was_masked);
    lv_label_set_text(lv_obj_get_child(btn, 0), was_masked ? LV_SYMBOL_EYE_OPEN : LV_SYMBOL_EYE_CLOSE);
}

/* 리스트에서 SSID 선택 시 "추가 팝업"으로 비밀번호 입력(사용자 지시) — 스캔목록 팝업 위에
 * 새로 스택되는 완전히 별개의 모달 */
static void cb_wifi_ssid_selected(lv_event_t *e)
{
    const char *ssid = (const char *)lv_event_get_user_data(e);
    strncpy(s_wifi_selected_ssid, ssid, sizeof(s_wifi_selected_ssid) - 1);
    s_wifi_selected_ssid[sizeof(s_wifi_selected_ssid) - 1] = '\0';

    lv_obj_t *box = create_modal();
    s_wifi_pw_box = box;
    /* 2026-08-29(사용자 지시: "화면의 2/3") — LV_PCT는 화면 해상도(1024x600/800x480 등
     * 보드별로 다름, waveshare_rgb_lcd_port.h 참고) 상관없이 항상 2/3이 되게 함 */
    lv_obj_set_width(box, LV_PCT(66));
    /* 2026-08-29 버그수정(사용자 리포트) — create_modal()은 화면 중앙정렬인데, 키보드는
     * 화면 하단에 도킹돼서 큰 면적을 차지함. 중앙에 있으면 팝업 하단(연결/취소 버튼)이
     * 키보드에 가려짐 — 위쪽으로 옮겨서 키보드와 안 겹치게 함 */
    lv_obj_align(box, LV_ALIGN_TOP_MID, 0, 20);
    create_modal_title(box, STR_TITLE_SETTING, MODAL_KIND_NORMAL);

    /* 2026-08-29(사용자 지적: "SSID-비번창 한 줄에 배치") — 세로로 4개 쌓이던 걸 한 줄로
     * 줄여서 키보드가 떠도 아래 연결/취소 버튼이 안 가리게 함 */
    lv_obj_t *pw_row = lv_obj_create(box);
    lv_obj_set_size(pw_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(pw_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(pw_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(pw_row, 0, 0);
    lv_obj_set_style_pad_all(pw_row, 0, 0);

    lv_obj_t *ssid_lbl = lv_label_create(pw_row);
    lv_label_set_text(ssid_lbl, s_wifi_selected_ssid);
    lv_obj_set_style_text_font(ssid_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-08-29 버그수정(사용자 리포트: "비번보이기 단추 토글 안됨") — 원래 눈 아이콘
     * 버튼을 텍스트 입력창의 *자식*으로 넣었었는데, 입력창 자체가 터치를 먼저 가로채서
     * (커서 이동/포커스 처리) 버튼 클릭이 전달 안 됐던 것으로 보임. 입력창과 버튼을
     * 같은 부모(pw_ta_wrap)의 *형제*로 분리하고, 버튼은 그 부모 기준으로 절대배치만
     * 해서 시각적으로만 입력창 안쪽에 겹쳐 보이게 함 — 터치 히트테스트는 서로 안 겹침 */
    lv_obj_t *pw_ta_wrap = lv_obj_create(pw_row);
    lv_obj_remove_style_all(pw_ta_wrap);
    lv_obj_set_flex_grow(pw_ta_wrap, 1);
    lv_obj_set_height(pw_ta_wrap, LV_SIZE_CONTENT);

    /* 별도 "비밀번호" 레이블 대신 placeholder 텍스트로 대체(사용자 지적: 레이블 제거) */
    s_wifi_password_ta = lv_textarea_create(pw_ta_wrap);
    lv_textarea_set_one_line(s_wifi_password_ta, true);
    lv_textarea_set_password_mode(s_wifi_password_ta, true);
    lv_textarea_set_placeholder_text(s_wifi_password_ta, ui_str(STR_LABEL_WIFI_PASSWORD));
    lv_obj_set_width(s_wifi_password_ta, LV_PCT(100));
    lv_obj_set_style_text_font(s_wifi_password_ta, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_pad_right(s_wifi_password_ta, 36, 0);  /* 안쪽 눈 아이콘과 텍스트 안 겹치게 */

    /* 2026-08-29(사용자 지시: "요즘 유행은 이 단추가... 텍스트 입력창 우측 끝 안쪽에
     * 조그맣게") — pw_ta_wrap 기준으로 오른쪽에 절대배치, 입력창의 자식이 아니라 형제.
     * LV_SYMBOL_EYE_OPEN/CLOSE는 이 앱 커스텀 폰트(NanumGothic TTF, ui_font_get)엔 없는
     * 글리프라 폰트를 명시적으로 안 지정 — LVGL 기본 내장 폰트로 떨어지는데, 그게 이
     * 심볼들을 갖고 있는 걸 키보드의 Enter/OK 키에서 이미 실측 확인함(사용자 확인) */
    lv_obj_t *pw_show_btn = lv_button_create(pw_ta_wrap);
    lv_obj_remove_style_all(pw_show_btn);
    lv_obj_set_size(pw_show_btn, 28, 28);
    lv_obj_align(pw_show_btn, LV_ALIGN_RIGHT_MID, -4, 0);
    lv_obj_add_flag(pw_show_btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(pw_show_btn, cb_wifi_toggle_password_visibility, LV_EVENT_CLICKED, NULL);
    lv_obj_t *pw_show_lbl = lv_label_create(pw_show_btn);
    lv_label_set_text(pw_show_lbl, LV_SYMBOL_EYE_CLOSE);  /* 기본 상태=마스킹됨=감은눈 */
    lv_obj_center(pw_show_lbl);

    /* 2026-08-29(사용자 지시: "이미 연결 중인 AP를 선택하면 비번이 미리 채워져 있으면" +
     * "여러 개 비번 저장 가능하지?") — 활성 슬롯뿐 아니라 예전에 저장했던 어떤 SSID든
     * 다시 선택하면 비번을 미리 채움(device_config_find_sta_password가 전체 슬롯 탐색) */
    const char *saved_pw = device_config_find_sta_password(s_wifi_selected_ssid);
    if (saved_pw) {
        lv_textarea_set_text(s_wifi_password_ta, saved_pw);
    }

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_wifi_pw_popup_close, NULL);
    s_wifi_connect_btn = add_modal_button(btn_row, STR_BTN_CONNECT, cb_wifi_connect_btn, NULL);

    if (!s_wifi_keyboard) {
        s_wifi_keyboard = lv_keyboard_create(lv_screen_active());
        /* 2026-08-29 버그수정(사용자 지적: "키보드 어떻게 닫아?") — 키보드 자체의 "✕"
         * (LV_EVENT_CANCEL)와 체크/Enter(LV_EVENT_READY) 키에 아무 것도 안 붙어있어서
         * 눌러도 반응이 없었음. 둘 다 그냥 키보드만 숨김(입력값 제출은 아래 "연결" 버튼
         * 전용 — 눌러서 실수로 바로 연결/재시작되는 걸 방지) */
        lv_obj_add_event_cb(s_wifi_keyboard, cb_wifi_keyboard_hide, LV_EVENT_READY, NULL);
        lv_obj_add_event_cb(s_wifi_keyboard, cb_wifi_keyboard_hide, LV_EVENT_CANCEL, NULL);
    }
    lv_obj_remove_flag(s_wifi_keyboard, LV_OBJ_FLAG_HIDDEN);  /* 이전에 숨겨졌을 수 있음 */
    lv_keyboard_set_textarea(s_wifi_keyboard, s_wifi_password_ta);
}

/* 2026-08-29 — esp_wifi_scan_start(NULL, false)는 비동기라, WIFI_EVENT_SCAN_DONE으로 완료를
 * 받음. 팝업이 닫힌 뒤 스캔이 뒤늦게 끝나는 경우 s_wifi_list가 NULL이라 그냥 무시(존재하지
 * 않는 위젯에 그리지 않도록 방어) */
static void wifi_scan_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base; (void)data;
    if (id != WIFI_EVENT_SCAN_DONE) return;
    if (!s_wifi_list) return;  /* 팝업이 이미 닫힘 */

    if (!s_wifi_scan_records || !s_wifi_scan_ssids) return;  /* 팝업 열 때 할당 안 됐으면 방어 */
    uint16_t num = WIFI_SCAN_MAX_RESULTS;
    esp_wifi_scan_get_ap_records(&num, s_wifi_scan_records);

    /* 2026-08-29 버그수정(사용자 리포트: 스캔 결과 도착 시점에 화면 전체가 깨지고 입력이
     * 먹통) — 이 핸들러는 esp_event 루프 태스크에서 도는데, LVGL은 스레드 안전하지 않아서
     * 그 오브젝트 트리를 LVGL 자신의 태스크가 렌더링하는 도중에 다른 태스크에서 동시에
     * lv_obj_clean/lv_list_add_button 등으로 건드리면 딱 이런 화면 깨짐+먹통이 남.
     * esp_lv_adapter_lock()으로 LVGL 조작 구간 전체를 감싸야 함 — 이 프로젝트의 다른 크로스
     * 태스크 LVGL 접근(main.c의 esp_lv_adapter_lock(-1) 사용)과 동일한 패턴 */
    if (esp_lv_adapter_lock(-1) != ESP_OK) return;

    lv_obj_clean(s_wifi_list);
    s_wifi_scan_count = 0;

    for (int i = 0; i < num && s_wifi_scan_count < WIFI_SCAN_MAX_RESULTS; i++) {
        const char *ssid = (const char *)s_wifi_scan_records[i].ssid;
        if (ssid[0] == '\0') continue;
        bool dup = false;
        for (int j = 0; j < s_wifi_scan_count; j++) {
            if (strcmp(s_wifi_scan_ssids[j], ssid) == 0) { dup = true; break; }
        }
        if (dup) continue;
        strncpy(s_wifi_scan_ssids[s_wifi_scan_count], ssid, sizeof(s_wifi_scan_ssids[0]) - 1);
        /* 2026-08-29 버그수정(사용자 리포트: "연결된 SSID가 별 표시도 없이 그대로") — 현재
         * 연결된 SSID를 리스트에서 구분 가능하게 표시. LV_SYMBOL_OK 같은 심볼은 이 프로젝트
         * 커스텀 TTF에 없는 글리프라(다른 곳에서 이미 겪은 문제) 일반 텍스트 표식으로 대체 */
        const char *active_ssid = device_config_get_sta_ssid();
        const char *own_ip = wifi_sta_get_own_ip_str();
        bool is_connected = (active_ssid[0] != '\0' && own_ip[0] != '\0' &&
                              strcmp(active_ssid, ssid) == 0);
        char label_buf[64];
        snprintf(label_buf, sizeof(label_buf), "%s%s (%d dBm)",
                 is_connected ? ui_str(STR_TAG_WIFI_CONNECTED) : "", ssid, (int)s_wifi_scan_records[i].rssi);
        lv_obj_t *btn = lv_list_add_button(s_wifi_list, NULL, label_buf);
        lv_obj_set_style_text_font(btn, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_add_event_cb(btn, cb_wifi_ssid_selected, LV_EVENT_CLICKED,
                             s_wifi_scan_ssids[s_wifi_scan_count]);
        s_wifi_scan_count++;
    }

    if (s_wifi_scan_count == 0) {
        lv_obj_t *lbl = lv_label_create(s_wifi_list);
        lv_label_set_text(lbl, ui_str(STR_MSG_WIFI_SCAN_EMPTY));
        lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    }

    esp_lv_adapter_unlock();
}

/* 2026-08-29 — cb_network_find_btn(최초 진입)과 cb_wifi_rescan_btn(팝업 안 "다시 찾기")이
 * 공유하는 실제 스캔 트리거. s_wifi_list가 이미 만들어져 있어야 함(팝업이 열린 상태) */
static void trigger_wifi_scan(void)
{
    lv_obj_clean(s_wifi_list);
    lv_obj_t *scanning_lbl = lv_label_create(s_wifi_list);
    lv_label_set_text(scanning_lbl, ui_str(STR_MSG_WIFI_SCANNING));
    lv_obj_set_style_text_font(scanning_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-08-29 버그수정(사용자 리포트: "팝업 뜨면서 찾는 기능은 안됨, 다시찾기 눌러야
     * 시작") — wifi_sta_set_reconnect_paused(true)는 향후 재연결만 막지, 팝업이
     * 뜨는 바로 그 순간 이미 진행 중이던 연결 시도까지 취소하진 않음. 그 시도가 아직 안
     * 끝난 채로 esp_wifi_scan_start()를 부르면 ESP_ERR_WIFI_STATE로 실패(IDF 특성:
     * 연결 시도 중엔 스캔 거부) — 그래서 최초 1회만 실패하고 "다시 찾기"(그땐 이미 그
     * 시도가 끝나있음)부터 되는 증상이었음. 스캔 직전에 확실히 disconnect()로 정리 */
    /* 2026-08-29 버그수정(사용자 지시: "찾기 팝업 열 때 먼저 끊지 마, 비번창에서 연결 누를
     * 때 끊어야 돼") — 여기서 미리 disconnect()하면 스캔만 열어봐도 실제 WiFi 연결이
     * 끊어져버리고, "이미 같은 AP" 단축 경로는 재연결을 안 시켜서 그대로 끊긴 채 남는 문제가
     * 있었음. 실제 접속 전환은 wifi_sta_test_connect()가 접속 시도 시점에 자체적으로
     * disconnect-then-connect를 이미 처리하므로, 여기서는 더 이상 선제적으로 끊지 않음 */
    if (esp_wifi_scan_start(NULL, false) != ESP_OK) {
        lv_obj_clean(s_wifi_list);
        lv_obj_t *lbl = lv_label_create(s_wifi_list);
        lv_label_set_text(lbl, ui_str(STR_MSG_WIFI_SCAN_EMPTY));
        lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    }
}

static void cb_wifi_rescan_btn(lv_event_t *e)
{
    (void)e;
    trigger_wifi_scan();
}

static void cb_network_find_btn(lv_event_t *e)
{
    (void)e;
    /* 2026-08-29 버그수정 — 스캔이 되려면 STA 재연결 루프가 잠깐 쉬어야 함(위
     * wifi_sta_set_reconnect_paused 주석 참고). 팝업 닫힐 때(cb_wifi_scan_popup_close/
     * close_wifi_popups) 반드시 해제됨 */
    wifi_sta_set_reconnect_paused(true);

    /* 2026-08-29(사용자 지시: "PSRAM도 몰아 넣어") — 최초 1회만 할당, 이후 재사용(찾기 팝업
     * 열 때마다 다시 만들 필요 없음) */
    if (!s_wifi_scan_ssids) {
        s_wifi_scan_ssids = heap_caps_calloc(WIFI_SCAN_MAX_RESULTS, sizeof(s_wifi_scan_ssids[0]), MALLOC_CAP_SPIRAM);
    }
    if (!s_wifi_scan_records) {
        s_wifi_scan_records = heap_caps_calloc(WIFI_SCAN_MAX_RESULTS, sizeof(wifi_ap_record_t), MALLOC_CAP_SPIRAM);
    }

    if (s_wifi_scan_popup) return;  /* 이미 열려있음 */

    /* 2026-09-08(사용자 지시 — "Wifi scan popup이 전화면이 아니고") — 전체화면 셸로 전환 */
    s_wifi_scan_popup = create_page_popup();
    add_page_popup_header(s_wifi_scan_popup, ui_str(STR_TITLE_WIFI_SCAN), cb_wifi_scan_popup_close, NULL);

    lv_obj_t *content = lv_obj_create(s_wifi_scan_popup);
    lv_obj_set_size(content, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_grow(content, 1);
    lv_obj_set_flex_flow(content, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(content, 12, 0);
    lv_obj_set_style_pad_row(content, 10, 0);
    lv_obj_set_style_border_width(content, 0, 0);

    /* 2026-08-29 사용자 지시 — 이미 연결된 네트워크가 있으면 표기, 없으면 "아직 없음" */
    s_wifi_status_lbl = lv_label_create(content);
    lv_obj_set_style_text_font(s_wifi_status_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_style(s_wifi_status_lbl, &style_text_muted, 0);
    update_wifi_status_label();

    s_wifi_list = lv_list_create(content);
    lv_obj_set_width(s_wifi_list, LV_PCT(100));
    lv_obj_set_flex_grow(s_wifi_list, 1);

    /* 2026-08-29 사용자 지시 — "다시 찾기"가 닫기 단추 왼쪽에 오도록 먼저 추가. 이 팝업은
     * 뭔가를 "취소"하는 게 아니라 그냥 닫는 거라 공용 STR_BTN_CANCEL 대신 전용
     * STR_BTN_CLOSE 사용(닫기는 이제 헤더의 X가 대신하므로 여기선 다시찾기만) */
    lv_obj_t *btn_row = lv_obj_create(content);
    lv_obj_set_size(btn_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(btn_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(btn_row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(btn_row, 0, 0);
    lv_obj_t *rescan_btn = lv_button_create(btn_row);
    lv_obj_add_event_cb(rescan_btn, cb_wifi_rescan_btn, LV_EVENT_CLICKED, NULL);
    lv_obj_t *rescan_lbl = lv_label_create(rescan_btn);
    lv_label_set_text(rescan_lbl, ui_str(STR_BTN_RESCAN));
    lv_obj_set_style_text_font(rescan_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    trigger_wifi_scan();
}

static void refresh_network_right_zone(void)
{
    if (!s_network_right_label || !s_network_find_btn) return;  /* 행이 아직 안 만들어짐 */

    bool ap_mode = device_config_get_wifi_ap_mode();
    const char *ip = wifi_sta_get_own_ip_str();

    if (ap_mode) {
        /* IP는 사용자가 바꿀 수 있는 값이 아니라 정보 표시일 뿐이라 평범한 라벨 */
        lv_label_set_text(s_network_right_label, ip);
        lv_obj_remove_flag(s_network_right_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_network_find_btn, LV_OBJ_FLAG_HIDDEN);
    } else {
        /* STA 모드는 항상 버튼 하나 — 연결 안 됐으면 캡션 "찾기", 연결됐으면 캡션이 SSID로
         * 바뀔 뿐 여전히 같은 버튼(눌러서 다른 AP로 재검색 가능, 2026-08-29 사용자 지적:
         * "연결된 AP가 있을 때 바꿀 방법이 없다" + "레이블이 단추 캡션이어야").
         * 2026-09-09(사용자 지적 — "상단바에는 연결된 AP SSID가 이미 보이고 있으니까
         * 내가 지적한 2군데는 버그야") — 2026-08-29엔 "찾기로 저장한 SSID 없으면 하드코딩
         * 폴백이어도 무조건 찾기로 표시"가 의도적 설계였지만, 이 설계 자체가 실제 연결
         * 정보가 있는데도 안 보여주는 버그로 재판정됨 — 상단바(wifi_sta_get_active_ssid
         * 그대로 사용)와 똑같이 "진짜 연결됐는지"(ip 유무)만으로 판단하도록 정정.
         * device_config_get_sta_ssid() 게이트 제거 */
        lv_obj_add_flag(s_network_right_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_network_find_btn, LV_OBJ_FLAG_HIDDEN);
        if (ip[0] != '\0') {
            lv_label_set_text(s_network_find_lbl, wifi_sta_get_active_ssid());
        } else {
            lv_label_set_text(s_network_find_lbl, ui_str(STR_BTN_FIND));
        }
    }
}

/* 2026-09-27(사용자 지시 — 전체화면 팝업 규칙) — 캠 설정은 적용 버튼 없이 바꾸는 즉시 저장, 전달은 캠이 깨어날 때
 * CASK CONFIG(2026-09-26 사용자 설계). 대상은 항상 이 팝업의 카메라(s_device_popup_node) */
static void cb_cam_capture_changed(lv_event_t *e)
{
    (void)e;
    uint16_t idx = lv_dropdown_get_selected(s_capture_interval_dd);
    if (idx >= (sizeof(s_capture_interval_values) / sizeof(s_capture_interval_values[0]))) return;
    node_hub_apply_cam_capture_interval_sec(s_device_popup_node.mac, s_capture_interval_values[idx]);
    ui_log_add("Capture interval saved - applied on next CAM wake");
}

static void cb_cam_xclk_changed(lv_event_t *e)
{
    (void)e;
    uint16_t idx = lv_dropdown_get_selected(s_xclk_dd);
    if (idx >= (sizeof(s_xclk_values) / sizeof(s_xclk_values[0]))) return;
    node_hub_apply_cam_xclk_mhz(s_device_popup_node.mac, (uint8_t)s_xclk_values[idx]);
    ui_log_add("XCLK saved - applied on next CAM wake");
}

/* 2026-10-21(사용자 설계 — AI 학습용 고정 촬영) — 수동값 글자: [0] 노출은 줄(정수), 게인·AWB는 배율 소수 둘째 자리(LVGL엔 %f가 없어 정수로 나눠 씀) */
static void man_value_text(int i, uint16_t v, char *out, size_t cap)
{
    if (i == 0) { snprintf(out, cap, "%u", (unsigned)v); return; }
    uint32_t den = (i == 1) ? 16 : 1024;
    uint32_t x100 = ((uint32_t)v * 100 + den / 2) / den;
    snprintf(out, cap, "%u.%02u", (unsigned)(x100 / 100), (unsigned)(x100 % 100));
}

static void cb_cam_auto_img_changed(lv_event_t *e)
{
    (void)e;
    bool on = lv_obj_has_state(s_auto_img_switch, LV_STATE_CHECKED);
    node_hub_apply_cam_auto_image(s_device_popup_node.mac, on);
    if (s_man_box) {
        if (on) lv_obj_add_flag(s_man_box, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_remove_flag(s_man_box, LV_OBJ_FLAG_HIDDEN);
    }
    ui_log_add(on ? "Auto exposure/color on - applied on next CAM wake" : "Auto exposure/color off (manual values) - applied on next CAM wake");
}

/* 롤러 하나 — 옵션 글(0~9 등), 처음 선택 */
static lv_obj_t *man_roller_add(lv_obj_t *row, const char *opts, int sel)
{
    lv_obj_t *r = lv_roller_create(row);
    lv_obj_set_flex_grow(r, 1);
    lv_obj_set_style_text_font(r, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_roller_set_options(r, opts, LV_ROLLER_MODE_NORMAL);
    lv_roller_set_selected(r, (uint16_t)(sel < 0 ? 0 : sel), LV_ANIM_OFF);
    return r;
}

static void man_rollers_clear(void)
{
    for (int i = 0; i < 4; i++) s_man_roller[i] = NULL;
    s_man_roller_idx = -1;
}

static void cb_man_roller_cancel(lv_event_t *e)
{
    man_rollers_clear();
    cb_modal_close(e);
}

/* 확인 — 롤러 자리값을 레지스터 값으로(노출 줄, 게인 ×16, AWB ×1024), 범위로 자르고 바로 저장 */
static void cb_man_roller_confirm(lv_event_t *e)
{
    int i = s_man_roller_idx;
    if (i >= 0 && i < DEVICE_CONFIG_MAN_COUNT && s_man_roller[0]) {
        uint16_t v[DEVICE_CONFIG_MAN_COUNT];
        device_config_get_cam_manual(s_device_popup_node.mac, v);
        if (i == 0) {
            uint32_t x = 0;
            for (int k = 0; k < 4; k++) x = x * 10 + lv_roller_get_selected(s_man_roller[k]);
            v[0] = (uint16_t)(x < 1 ? 1 : x);
        } else {
            uint32_t whole = lv_roller_get_selected(s_man_roller[0]) + (i == 1 ? 1 : 0);   /* 게인 롤러는 1부터 */
            uint32_t x100 = whole * 100 + lv_roller_get_selected(s_man_roller[1]) * 10 + lv_roller_get_selected(s_man_roller[2]);
            uint32_t den = (i == 1) ? 16 : 1024, lo = (i == 1) ? 16 : 1, hi = (i == 1) ? 1023 : 4095;
            uint32_t raw = (x100 * den + 50) / 100;
            v[i] = (uint16_t)(raw < lo ? lo : raw > hi ? hi : raw);
        }
        node_hub_apply_cam_manual_image(s_device_popup_node.mac, v);
        if (s_man_lbl[i]) {
            char t[12];
            man_value_text(i, v[i], t, sizeof(t));
            lv_label_set_text(s_man_lbl[i], t);
        }
        ui_log_add("Manual exposure/color value saved - applied on next CAM wake");
    }
    man_rollers_clear();
    cb_modal_close(e);
}

/* 수동값 칸을 누르면 롤러 팝업(릴레이 open_value_roller_popup과 같은 모양): 노출 = [천][백][십][일],
 * 게인 = [1~63] . [0~9][0~9], AWB = [0~3] . [0~9][0~9] */
static void cb_man_value_tap(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_man_roller_idx >= 0 || i < 0 || i >= DEVICE_CONFIG_MAN_COUNT) return;
    uint16_t v[DEVICE_CONFIG_MAN_COUNT];
    device_config_get_cam_manual(s_device_popup_node.mac, v);
    s_man_roller_idx = i;

    lv_obj_t *box = create_modal();
    create_modal_title(box, s_man_label_ids[i], MODAL_KIND_NORMAL);
    lv_obj_t *row = lv_obj_create(box);
    lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_style_pad_column(row, 8, 0);
    static const char *const opts_09 = "0\n1\n2\n3\n4\n5\n6\n7\n8\n9";
    if (i == 0) {
        uint32_t x = v[0] > 9999 ? 9999 : v[0];
        s_man_roller[0] = man_roller_add(row, opts_09, (int)(x / 1000));
        s_man_roller[1] = man_roller_add(row, opts_09, (int)(x / 100 % 10));
        s_man_roller[2] = man_roller_add(row, opts_09, (int)(x / 10 % 10));
        s_man_roller[3] = man_roller_add(row, opts_09, (int)(x % 10));
    } else {
        uint32_t den = (i == 1) ? 16 : 1024;
        uint32_t x100 = ((uint32_t)v[i] * 100 + den / 2) / den;
        char opts1[200];
        opts1[0] = '\0';
        int first = (i == 1) ? 1 : 0, last = (i == 1) ? 63 : 3;
        for (int k = first; k <= last; k++) {
            char t[6];
            snprintf(t, sizeof(t), (k == first) ? "%d" : "\n%d", k);
            strncat(opts1, t, sizeof(opts1) - strlen(opts1) - 1);
        }
        int whole = (int)(x100 / 100);
        if (whole < first) whole = first;
        if (whole > last) whole = last;
        s_man_roller[0] = man_roller_add(row, opts1, whole - first);
        lv_obj_t *dot = lv_label_create(row);
        lv_label_set_text(dot, ".");
        lv_obj_set_style_text_font(dot, ui_font_get(UI_FONT_SIZE_18), 0);
        s_man_roller[1] = man_roller_add(row, opts_09, (int)(x100 / 10 % 10));
        s_man_roller[2] = man_roller_add(row, opts_09, (int)(x100 % 10));
    }
    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_man_roller_cancel, NULL);
    add_modal_button(btn_row, STR_BTN_CONFIRM, cb_man_roller_confirm, NULL);
}

/* 측정 주기(2026-09-05) — 센스는 매 웨이크 SENS_CONFIG_SET을 다시 받아가므로 저장만 하면 다음 웨이크에 반영.
 * 2026-09-27(전체화면 팝업 규칙) — 적용 버튼 없이 선택 즉시 저장 */
static void cb_sens_measure_interval_changed(lv_event_t *e)
{
    (void)e;
    if (!s_has_selected_sensor) return;
    uint16_t idx = lv_dropdown_get_selected(s_sens_measure_dd);
    uint32_t sec = (idx < (sizeof(s_sens_measure_interval_values) / sizeof(s_sens_measure_interval_values[0])))
                   ? s_sens_measure_interval_values[idx] : s_sens_measure_interval_values[0];
    node_hub_apply_sens_sample_interval_sec(s_selected_sensor_mac, sec);
    ui_log_add("Measure period saved - applied on next Sens wake");
}

/* 응답성 드롭다운 선택값의 풀이를 별도 도움말 텍스트로 표시(2026-08-10) — 드롭다운 자체엔
 * 짧은 라벨(1초/3초/...)만 있어서, 그 값이 실제로 뭘 뜻하는지(즉시/빠름/균형/절전/최대절전)
 * 를 s_response_help_label에 채움. 순서는 s_response_interval_values와 반드시 같이 맞출 것 */
static void update_response_help_text(void)
{
    static const ui_str_id_t s_help_ids[] = {
        STR_RESPONSE_HELP_0, STR_RESPONSE_HELP_1, STR_RESPONSE_HELP_2,
        STR_RESPONSE_HELP_3, STR_RESPONSE_HELP_4,
    };
    uint16_t idx = lv_dropdown_get_selected(s_response_interval_dd);
    if (idx < (sizeof(s_help_ids) / sizeof(s_help_ids[0]))) {
        lv_label_set_text(s_response_help_label, ui_str(s_help_ids[idx]));
    }
}

/* 2026-09-27(전체화면 팝업 규칙) — 적용 버튼 없이 선택 즉시 저장, 각 캠이 다음 웨이크에 CASK CONFIG로 받아감 */
static void cb_response_interval_changed(lv_event_t *e)
{
    (void)e;
    uint16_t idx = lv_dropdown_get_selected(s_response_interval_dd);
    uint32_t sec = (idx < (sizeof(s_response_interval_values) / sizeof(s_response_interval_values[0])))
                   ? s_response_interval_values[idx] : s_response_interval_values[0];
    node_hub_apply_response_interval_sec(sec);
    update_response_help_text();
    ui_log_add("Response interval saved - applied on next CAM wake");
}

/* 적응형 반응시간 — CAM에 안 보내는 Cntl 내부값(node_hub.c 참고). 2026-09-27(전체화면 팝업 규칙) — 선택 즉시 저장 */
static void cb_adaptive_response_changed(lv_event_t *e)
{
    (void)e;
    uint16_t idx = lv_dropdown_get_selected(s_adaptive_response_dd);
    uint32_t sec = (idx < (sizeof(s_adaptive_response_values) / sizeof(s_adaptive_response_values[0])))
                   ? s_adaptive_response_values[idx] : 0;
    device_config_set_adaptive_response_sec(sec);
}


/* 2026-09-26(설계 6단계) — 브릿지 PONG이 끊기면 한 번 경고(에러 이력·아이콘), 다시 오면 정보 로그 */
static void refresh_bridge_health(lv_timer_t *t)
{
    (void)t;
    /* 2026-10-18 — 브릿지마다(번호+1로 표시: Bridge 1 = 재브, Bridge 2 = 보브) */
    static bool s_warned[CAN_BRIDGE_MAX_BRIDGES];
    for (uint8_t b = 0; b < CAN_BRIDGE_MAX_BRIDGES; b++) {
        bool silent = can_bridge_bridge_is_silent(b);
        if (silent && !s_warned[b]) {
            ui_log_add_err(b == 0 ? UI_ERR_BRIDGE_NORESPONSE : UI_ERR_BRIDGE2_NORESPONSE,
                           "Bridge %u not responding - reset sent, power-cycle if it continues", (unsigned)b + 1);
            s_warned[b] = true;
        } else if (!silent && s_warned[b]) {
            ui_log_add("Bridge %u responding again", (unsigned)b + 1);
            s_warned[b] = false;
        }
    }
}


static void cb_auto_connect_known_changed(lv_event_t *e)
{
    (void)e;
    device_config_set_auto_connect_known(lv_obj_has_state(s_auto_connect_known_switch, LV_STATE_CHECKED));
}

/* new가 켜지면 known을 강제로 켠 채 비활성화(사용자 지적: "2번이면 1번을 만족시키는
 * 조건이라 UI를 잘 만들어야지") — new가 꺼지면 known은 저장된 실제 값으로 되돌리고 다시
 * 조작 가능하게 함 */
static void cb_auto_connect_new_changed(lv_event_t *e)
{
    (void)e;
    bool enable = lv_obj_has_state(s_auto_connect_new_switch, LV_STATE_CHECKED);
    device_config_set_auto_connect_new(enable);
    if (enable) {
        lv_obj_add_state(s_auto_connect_known_switch, LV_STATE_CHECKED);
        lv_obj_add_state(s_auto_connect_known_switch, LV_STATE_DISABLED);
    } else {
        lv_obj_clear_state(s_auto_connect_known_switch, LV_STATE_DISABLED);
        if (device_config_get_auto_connect_known()) {
            lv_obj_add_state(s_auto_connect_known_switch, LV_STATE_CHECKED);
        } else {
            lv_obj_clear_state(s_auto_connect_known_switch, LV_STATE_CHECKED);
        }
    }
}

/* 페이지콘트롤 — 페이지탭 3개(상황판/통계/설정). 로고 + 상황판/통계 탭 내용(원래 데모의
 * Profile/Analytics 위젯)은 고치기 전 상태 그대로 활용 — 설정 탭만 새로 만든 그룹박스로 교체 */
/* 2026-08-29 버그수정(사용자 리포트: "찾기" 팝업이 30초 넘게 "검색 중..."에 멈춤) — 원래
 * ui_init()이 이 등록을 직접 했는데, ui_init()은 node_hub_init()보다 먼저 호출되고
 * (main.c app_main 참고) esp_event_loop_create_default()는 node_hub_init() 내부에서
 * 호출됨 — 즉 등록 시점에 기본 이벤트루프가 아직 없어서 esp_event_handler_register()가
 * 조용히 실패하고 있었음(반환값 확인 안 해서 못 잡음). main.c의 ip_event_handler 등록과
 * 똑같은 이유로, main.c가 node_hub_init() 호출 *이후*에 이 함수를 불러줘야 함 */
void ui_main_register_wifi_events(void)
{
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_SCAN_DONE, &wifi_scan_event_handler, NULL));
}

/* ════════════════════════════════════════════════════════════
 * 2026-09-04(사용자 설계: "PC 원격제어처럼") — 웹 입력을 실제 탭/팝업/확인 시퀀스로 합성.
 * 웹(httpd 태스크)이 직접 node_hub_request_pair() 등을 부르는 대신, 온디바이스 탭이
 * 눌렀을 그 위젯에 그대로 lv_event_send()를 보냄 — 그래야 로직이 갈라질 여지가 없음
 * (project_cntl_web_full_ui_injection_design_2026_09_04 메모리 참고).
 * ════════════════════════════════════════════════════════════ */

/* 모달의 자식들 중 특정 콜백이 등록된 위젯을 찾음(재귀) — 확인 버튼을 찾는 용도.
 * 팝업 생성엔 무선 왕복이 없어 동기적으로 이어지므로, 방금 탭 합성한 직후 바로 써도 됨 */
static lv_obj_t *find_widget_by_event_cb(lv_obj_t *root, lv_event_cb_t target_cb)
{
    if (!root) return NULL;
    uint32_t child_cnt = lv_obj_get_child_cnt(root);
    for (uint32_t i = 0; i < child_cnt; i++) {
        lv_obj_t *child = lv_obj_get_child(root, i);
        if (lv_obj_get_user_data(child) == (void *)target_cb) return child;
        lv_obj_t *found = find_widget_by_event_cb(child, target_cb);
        if (found) return found;
    }
    return NULL;
}

/* httpd 태스크에서 LVGL 태스크의 함수를 동기 호출하듯 실행 — lv_event_send()는 LVGL
 * 태스크에서만 안전해서 lv_async_call()로 미루되, "합성 자체가 성공했는지"(위젯을
 * 찾았는지)는 즉시(동기적으로) 알아야 함. 단일 슬롯 — "웹과 앱이 동시 작업하지 않는다"는
 * 전제(사용자 확인) 하에 안전함 */
static SemaphoreHandle_t s_inject_done_sem = NULL;
static bool (*s_inject_fn)(void *arg) = NULL;
static void  *s_inject_arg = NULL;
static bool   s_inject_result = false;

static void cb_async_inject_trampoline(void *user_data)
{
    (void)user_data;
    s_inject_result = s_inject_fn ? s_inject_fn(s_inject_arg) : false;
    xSemaphoreGive(s_inject_done_sem);
}

static bool run_on_lvgl_task(bool (*fn)(void *arg), void *arg, uint32_t timeout_ms)
{
    if (!s_inject_done_sem) s_inject_done_sem = xSemaphoreCreateBinary();
    s_inject_fn  = fn;
    s_inject_arg = arg;
    xSemaphoreTake(s_inject_done_sem, 0);  /* 이전에 남아있을 수 있는 신호 비움 */
    ui_post(cb_async_inject_trampoline, NULL);
    if (xSemaphoreTake(s_inject_done_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;
    return s_inject_result;
}

static lv_obj_t *find_camera_row_by_mac(const uint8_t *mac)
{
    for (int i = 0; i < s_camera_row_count; i++) {
        if (memcmp(s_camera_row_macs[i], mac, 6) == 0) return s_camera_row_objs[i];
    }
    return NULL;
}

static bool inject_fn_connect(void *arg)
{
    const uint8_t *mac = (const uint8_t *)arg;
    /* 2026-09-07 버그수정(사용자 지적 — "앞으로 테스트 때도 문제가 될 것 같아서") — 이미
     * 연결된 상태에서 행을 탭하면 cb_camera_item_clicked()가 연결이 아니라 연결해제
     * 확인팝업을 띄움. 이 함수는 pair_confirm 버튼만 찾으므로 그 경우 못 찾고 false를
     * 반환하면서 연결해제 팝업만 화면에 덩그러니 남는 사고가 났음 — 이미 연결됐으면
     * 애초에 아무것도 안 건드리고 바로 성공 처리 */
    if (node_hub_get_conn_state(mac) != HUB_CONN_STATE_WAITING) return true;
    lv_obj_t *row = find_camera_row_by_mac(mac);
    if (!row) return false;  /* 지금 목록에 없음 */
    lv_obj_send_event(row, LV_EVENT_CLICKED, NULL);  /* -> cb_camera_item_clicked -> show_pair_confirm_popup */
    lv_obj_t *confirm = find_widget_by_event_cb(s_last_modal, cb_pair_confirm);
    if (!confirm) return false;
    lv_obj_send_event(confirm, LV_EVENT_CLICKED, NULL);  /* -> cb_pair_confirm -> node_hub_request_pair() */
    return true;
}

/* 2026-09-27(3002 조사 — 사용자 지시 "네가 직접 수동촬영해") — 카메라 선택 + "지금 촬영" 버튼 탭 합성. 실제 버튼과
 * 같은 cb_capture_now 경로(연결 확인 → 진행 팝업 → PHOTO_REQUEST)를 그대로 탐. 연결 안 된 캠이면 false */
static bool inject_fn_capture_now(void *arg)
{
    const uint8_t *mac = (const uint8_t *)arg;
    if (node_hub_get_conn_state(mac) == HUB_CONN_STATE_WAITING) return false;
    select_camera(mac);
    cb_capture_now(NULL);
    return true;
}

/* 2026-11-23 임시(사용자 — "Summary 웹 주소를 눌러도 QR 팝업이 안 뜸") — 웹 주소 글자 가운데를 누르면 어느 객체가 받는지
 * (LVGL 입력과 같은 순서: 시스템 층 → 위 층 → 화면). 출시 전 지움(임시 API 목록) */
static char s_hittest_buf[768];
static const char *hittest_name(lv_obj_t *o)
{
    if (!o) return "none";
    if (o == s_web_url_label) return "web_url";
    if (o == s_web_prefix_label) return "web_prefix";
    if (o == s_web_row) return "web_row";
    if (o == s_mem_status_label) return "mem";
    for (int b = 0; b < CAN_BRIDGE_MAX_BRIDGES; b++) if (o == s_bridge_status_label[b]) return b ? "bridge1" : "bridge0";
    if (o == lv_layer_top()) return "layer_top";
    if (o == lv_layer_sys()) return "layer_sys";
    if (o == lv_screen_active()) return "screen";
    return "?";
}
static int hittest_put(int n, const char *tag, lv_obj_t *o)
{
    lv_area_t a = { 0 };
    if (o) lv_obj_get_coords(o, &a);
    return n + snprintf(s_hittest_buf + n, sizeof(s_hittest_buf) - n, "%s=%s(%p) [%d,%d-%d,%d] click=%d hidden=%d\n", tag,
                        hittest_name(o), (void *)o, (int)a.x1, (int)a.y1, (int)a.x2, (int)a.y2,
                        o ? lv_obj_has_flag(o, LV_OBJ_FLAG_CLICKABLE) : -1, o ? lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN) : -1);
}
static bool inject_fn_hittest(void *arg)
{
    int mode = *(int *)arg;   /* 0 = 판정만, 1 = 웹 주소에 CLICKED 보냄, 2 = 방금 뜬 팝업 닫기 */
    int n = 0;
    if (mode == 2) {
        if (s_last_modal) { lv_obj_delete(lv_obj_get_parent(s_last_modal)); s_last_modal = NULL; resume_bg_timers(); }
        snprintf(s_hittest_buf, sizeof(s_hittest_buf), "closed\n");
        return true;
    }
    if (mode == 1) {
        lv_obj_t *before = s_last_modal;
        if (s_web_url_label) lv_obj_send_event(s_web_url_label, LV_EVENT_CLICKED, NULL);
        snprintf(s_hittest_buf, sizeof(s_hittest_buf), "clicked: modal %s\n", s_last_modal != before ? "created" : "NOT created");
        return true;
    }
    if (!s_web_url_label) { snprintf(s_hittest_buf, sizeof(s_hittest_buf), "no web_url label\n"); return true; }
    lv_area_t a;
    lv_obj_get_coords(s_web_url_label, &a);
    lv_point_t p = { (a.x1 + a.x2) / 2, (a.y1 + a.y2) / 2 };
    n = snprintf(s_hittest_buf, sizeof(s_hittest_buf), "point %d,%d\n", (int)p.x, (int)p.y);
    n = hittest_put(n, "url", s_web_url_label);
    n = hittest_put(n, "row", s_web_row);
    for (int b = 0; b < CAN_BRIDGE_MAX_BRIDGES; b++) n = hittest_put(n, b ? "br1" : "br0", s_bridge_status_label[b]);
    lv_obj_t *hit = lv_indev_search_obj(lv_layer_sys(), &p);
    if (!hit) hit = lv_indev_search_obj(lv_layer_top(), &p);
    if (!hit) hit = lv_indev_search_obj(lv_screen_active(), &p);
    n = hittest_put(n, "HIT", hit);
    for (lv_obj_t *o = hit ? lv_obj_get_parent(hit) : NULL; o && n < (int)sizeof(s_hittest_buf) - 120; o = lv_obj_get_parent(o))
        n = hittest_put(n, " parent", o);
    return true;
}
/* 2026-11-23 임시 — PIN 입력판 조작 합성(복구 키 시험): L 잠금, O 잠금 풀기 입력판 열기, F "PIN을 잊으셨나요?", 0-9 숫자 키,
 * X 취소, B 지우기. 끝나면 제목·안내·메시지·점 표시를 돌려줌. 출시 전 지움 */
static const char *s_pin_seq;
static void pin_press_key(char c)
{
    if (!s_pin_btnm) return;
    uint32_t id;
    if (c == 'X') id = PIN_BTN_CANCEL;
    else if (c == 'B') id = PIN_BTN_BACKSPACE;
    else if (c == '0') id = 10;
    else id = (uint32_t)(c - '1');   /* 1..9 → 0..8 (줄바꿈은 번호에 안 셈) */
    lv_buttonmatrix_set_selected_button(s_pin_btnm, id);
    lv_obj_send_event(s_pin_btnm, LV_EVENT_VALUE_CHANGED, NULL);
}
static bool inject_fn_pin_seq(void *arg)
{
    (void)arg;
    for (const char *c = s_pin_seq; *c; c++) {
        if (*c == 'L') pin_lock_engage();
        else if (*c == 'O') { if (s_pin_locked && !s_pin_box) pin_open_box(PIN_MODE_UNLOCK); }
        else if (*c == 'F') { if (s_pin_forgot_btn) lv_obj_send_event(s_pin_forgot_btn, LV_EVENT_CLICKED, NULL); }
        else if ((*c >= '0' && *c <= '9') || *c == 'X' || *c == 'B') pin_press_key(*c);
    }
    snprintf(s_hittest_buf, sizeof(s_hittest_buf), "locked=%d mode=%d title=%s\ninfo=%s\nmsg=%s\ndots=%s\nforgot=%s pin_set=%d\n",
             s_pin_locked, (int)s_pin_mode, s_pin_title ? lv_label_get_text(s_pin_title) : "-",
             s_pin_info ? lv_label_get_text(s_pin_info) : "-", s_pin_msg ? lv_label_get_text(s_pin_msg) : "-",
             s_pin_dots ? lv_label_get_text(s_pin_dots) : "-",
             !s_pin_forgot_btn ? "none" : lv_obj_has_flag(s_pin_forgot_btn, LV_OBJ_FLAG_HIDDEN) ? "hidden" : "shown",
             web_auth_enabled());
    return true;
}
const char *ui_main_debug_pin_seq(const char *seq)
{
    s_pin_seq = seq;
    if (!run_on_lvgl_task(inject_fn_pin_seq, NULL, 2000)) return "timeout\n";
    return s_hittest_buf;
}

/* 2026-11-23 임시 — 카메라 팝업 열기(1)·닫기(0) 합성(메모리 A/B 시험). 출시 전 지움 */
static bool inject_fn_cam_popup(void *arg)
{
    int open = *(int *)arg;
    if (open) build_camera_tab(); else if (s_camera_popup) teardown_camera_tab();
    snprintf(s_hittest_buf, sizeof(s_hittest_buf), "cam popup %s\n", s_camera_popup ? "open" : "closed");
    return true;
}
const char *ui_main_debug_cam_popup(int open)
{
    static int s_open;
    s_open = open;
    if (!run_on_lvgl_task(inject_fn_cam_popup, &s_open, 2000)) return "timeout\n";
    return s_hittest_buf;
}

const char *ui_main_debug_hittest(int mode)
{
    static int s_mode;
    s_mode = mode;
    if (!run_on_lvgl_task(inject_fn_hittest, &s_mode, 1000)) return "timeout\n";
    return s_hittest_buf;
}

bool ui_main_inject_capture_now(const uint8_t *mac)
{
    static uint8_t mac_copy[6];
    memcpy(mac_copy, mac, 6);
    return run_on_lvgl_task(inject_fn_capture_now, mac_copy, 1000);
}

bool ui_main_inject_connect(const uint8_t *mac)
{
    static uint8_t mac_copy[6];
    memcpy(mac_copy, mac, 6);
    return run_on_lvgl_task(inject_fn_connect, mac_copy, 1000);
}

/* 2026-09-06(사용자 지시 — 야간 자동 테스트용) — 센스 행은 카메라 행과 별도 리스트
 * (s_sensor_row_objs/macs)라서 find_camera_row_by_mac 재사용이 안 됨. 확인팝업 콜백은
 * cb_pair_confirm 그대로 공용(cb_sensor_item_clicked가 show_pair_confirm_popup을
 * CAM과 동일하게 씀) */
static lv_obj_t *find_sensor_row_by_mac(const uint8_t *mac)
{
    for (int i = 0; i < s_sensor_row_count; i++) {
        if (memcmp(s_sensor_row_macs[i], mac, 6) == 0) return s_sensor_row_objs[i];
    }
    return NULL;
}

static bool inject_fn_connect_sensor(void *arg)
{
    const uint8_t *mac = (const uint8_t *)arg;
    /* 2026-09-07 버그수정 — inject_fn_connect()와 동일 이유(사용자 지적: "앞으로 테스트
     * 때도 문제가 될 것 같아서") — 이미 연결됐으면 연결해제 확인팝업이 뜨는 걸 막음 */
    if (node_hub_get_conn_state(mac) != HUB_CONN_STATE_WAITING) return true;
    lv_obj_t *row = find_sensor_row_by_mac(mac);
    if (!row) return false;
    lv_obj_send_event(row, LV_EVENT_CLICKED, NULL);  /* -> cb_sensor_item_clicked -> show_pair_confirm_popup */
    lv_obj_t *confirm = find_widget_by_event_cb(s_last_modal, cb_pair_confirm);
    if (!confirm) return false;
    lv_obj_send_event(confirm, LV_EVENT_CLICKED, NULL);  /* -> cb_pair_confirm -> node_hub_request_pair() */
    return true;
}

bool ui_main_inject_connect_sensor(const uint8_t *mac)
{
    static uint8_t mac_copy[6];
    memcpy(mac_copy, mac, 6);
    return run_on_lvgl_task(inject_fn_connect_sensor, mac_copy, 1000);
}

/* 2026-09-06(사용자 지시 — 야간 자동 테스트용) — 응답성(response_interval) 드롭다운 선택
 * + Apply 버튼 탭까지 그대로 합성. sec가 s_response_interval_values(0/3/10/30/60)에
 * 없으면 실패 */
static bool inject_fn_set_response_interval(void *arg)
{
    uint32_t sec = *(uint32_t *)arg;
    int idx = find_value_index(s_response_interval_values,
        sizeof(s_response_interval_values) / sizeof(s_response_interval_values[0]), sec);
    if (idx < 0 || !s_response_interval_dd) return false;
    lv_dropdown_set_selected(s_response_interval_dd, (uint16_t)idx);
    lv_obj_send_event(s_response_interval_dd, LV_EVENT_VALUE_CHANGED, NULL);  /* -> cb_response_interval_changed(즉시 저장) */
    return true;
}

bool ui_main_inject_set_response_interval(uint32_t sec)
{
    static uint32_t sec_copy;
    sec_copy = sec;
    return run_on_lvgl_task(inject_fn_set_response_interval, &sec_copy, 1000);
}

/* 2026-09-08(연결 기능 주화면 이관 — 이 함수 안전성을 위한 수정) — 연결된 카메라는 이제
 * s_camera_row_*(대기중 전용)가 아니라 s_camera_dash_row_*(연결됨)에 있음. 행 라벨의
 * 부모가 클릭 이벤트 리스너가 걸린 행 컨테이너(cb_camera_dash_row_clicked 참고) */
static lv_obj_t *find_camera_dash_row_by_mac(const uint8_t *mac)
{
    for (int i = 0; i < s_camera_dash_row_count; i++) {
        if (memcmp(s_camera_dash_row_macs[i], mac, 6) == 0) return lv_obj_get_parent(s_camera_dash_row_objs[i]);
    }
    return NULL;
}

static bool inject_fn_disconnect(void *arg)
{
    const uint8_t *mac = (const uint8_t *)arg;
    lv_obj_t *row = find_camera_dash_row_by_mac(mac);
    if (!row) return false;
    lv_obj_send_event(row, LV_EVENT_CLICKED, NULL);  /* -> cb_camera_dash_row_clicked -> build_device_popup */
    if (!s_device_disconnect_btn) return false;
    lv_obj_send_event(s_device_disconnect_btn, LV_EVENT_CLICKED, NULL);  /* -> cb_device_disconnect_clicked ->
                                                                             show_confirm_popup */
    lv_obj_t *confirm = find_widget_by_event_cb(s_last_modal, cb_confirm_yes_trampoline);
    if (!confirm) return false;
    lv_obj_send_event(confirm, LV_EVENT_CLICKED, NULL);  /* -> cb_confirm_yes_trampoline -> cb_device_disconnect_confirm */
    return true;
}

bool ui_main_inject_disconnect(const uint8_t *mac)
{
    static uint8_t mac_copy[6];
    memcpy(mac_copy, mac, 6);
    return run_on_lvgl_task(inject_fn_disconnect, mac_copy, 1000);
}

/* 2026-09-07(사용자 지시 — 어젯밤 이미 쌓인 이산화탄소 0 레코드 정리용) — 삭제 버튼+확인
 * 팝업 둘 다 탭 합성, 다른 확인팝업류(unpair 등)와 동일 패턴 */
static bool inject_fn_delete_stats(void *arg)
{
    (void)arg;
    if (!s_stats_delete_btn) return false;
    lv_obj_send_event(s_stats_delete_btn, LV_EVENT_CLICKED, NULL);  /* -> cb_delete_stats_tap -> show_confirm_popup */
    lv_obj_t *confirm = find_widget_by_event_cb(s_last_modal, cb_confirm_yes_trampoline);
    if (!confirm) return false;
    lv_obj_send_event(confirm, LV_EVENT_CLICKED, NULL);  /* -> cb_confirm_yes_trampoline -> cb_delete_stats_confirmed */
    return true;
}

bool ui_main_inject_delete_stats(void)
{
    return run_on_lvgl_task(inject_fn_delete_stats, NULL, 1000);
}

/* 2026-09-19(SD 제거 재설계 — "웹은 콘에 기생") — 목록갱신이 이제 로컬 SD 읽기라 완전히
 * 동기(run_on_lvgl_task가 리턴하는 시점엔 이미 s_current_list가 최신 상태) — 예전의
 * 세대번호/비파괴적 완료-확인 채널이 필요 없어짐(그건 CAM 응답을 "기다려야" 했던 ESP-NOW
 * 왕복 시절 설계) */
static bool inject_fn_list_refresh(void *arg)
{
    (void)arg;
    if (!s_camera_renew_btn || !s_has_selected_cam) return false;
    lv_obj_send_event(s_camera_renew_btn, LV_EVENT_CLICKED, NULL);  /* -> cb_renew_list, 동기 완료 */
    return true;
}

bool ui_main_inject_list_refresh(void)
{
    return run_on_lvgl_task(inject_fn_list_refresh, NULL, 1000);
}

/* 목록에서 실제로 새로고침된 결과를 그대로 복사해줌 — 웹이 독자적으로 photo_storage를
 * 다시 읽지 않고, 콘 화면이 지금 보여주고 있는 바로 그 배열을 읽어가게 함("기생" 원칙:
 * 웹이 보는 것과 콘 화면이 보여주는 것이 항상 같은 소스). out_cap은 PHOTO_LIST_PAGE_SIZE
 * 이상이면 전부 들어옴 */
int ui_main_get_photo_list(photo_storage_item_t *out, int out_cap)
{
    int n = (s_current_list_count < out_cap) ? s_current_list_count : out_cap;
    if (s_current_list && n > 0) memcpy(out, s_current_list, sizeof(photo_storage_item_t) * (size_t)n);
    return n;
}

static bool inject_fn_photo_select(void *arg)
{
    uint32_t packed = *(uint32_t *)arg;
    uint32_t child_cnt = lv_obj_get_child_cnt(s_photo_list);
    for (uint32_t i = 0; i < child_cnt; i++) {
        lv_obj_t *row = lv_obj_get_child(s_photo_list, i);
        /* 2026-09-04(웹 합성용) — 행 생성 시 lv_obj_set_user_data()로 (kind,seq)를 매달아둠
         * (refresh_photo_list_ui() 참고) — 이벤트 콜백 user_data(공개 API로 못 읽음)와는
         * 별개인 위젯 자체의 범용 슬롯 */
        if ((uint32_t)(uintptr_t)lv_obj_get_user_data(row) == packed) {
            lv_obj_send_event(row, LV_EVENT_CLICKED, NULL);  /* -> cb_photo_row_select, 동기 완료 */
            return true;
        }
    }
    return false;  /* 지금 목록(=지금 페이지)에 없는 (kind,seq) — 웹이 가져간 목록이 낡았거나
                       다른 페이지에 있음 */
}

bool ui_main_inject_photo_select(uint8_t kind, uint32_t seq)
{
    static uint32_t packed_copy;
    packed_copy = pack_photo_id(kind, seq);
    return run_on_lvgl_task(inject_fn_photo_select, &packed_copy, 1000);
}


/* 2026-09-19 — 웹의 "원본 그대로 보기"(/photo, /api/photo_fetch)가 씀. 로컬 SD 읽기라
 * ui_main_inject_photo_select()가 반환한 시점엔 이미 display_photo()까지 동기로 끝나있어서
 * 그 결과(s_photo_raw_buf)를 그대로 넘겨주면 됨 — 웹이 독자적으로 다시 읽지 않음("기생" 원칙) */
/* 2026-10-20(사용자 결정 — 사진 보기 메모리) — 예전엔 화면이 1MB 버퍼에 들고 있는 원본을 웹이 그대로 가져갔음. 이제 화면은 디코드
 * 동안만 사진 크기만큼 잡고 바로 놓으므로, 웹은 "지금 선택된 사진이 무엇인지"만 받아 저장소에서 직접 나눠 읽음 */
bool ui_main_get_selected_photo_ref(uint8_t out_mac[6], uint8_t *out_kind, uint32_t *out_seq)
{
    if (!s_has_selected_photo || !s_has_selected_cam) return false;
    memcpy(out_mac, s_selected_cam_mac, 6);
    *out_kind = s_selected_kind;
    *out_seq = s_selected_seq;
    return true;
}

bool ui_main_get_selected_photo_id(uint8_t *out_kind, uint32_t *out_seq)
{
    if (!s_has_selected_photo) return false;
    *out_kind = s_selected_kind;
    *out_seq = s_selected_seq;
    return true;
}

/* 2026-09-07(임시 진단 — 사용자 실측 리포트: "탭 선택 몇 번 하고 나면 3K가 줄어드는데") —
 * 탭 전환 자체는 지금 LVGL 콘텐츠 스크롤일 뿐 새 위젯 할당 이유가 없어야 하는데, 실측으로
 * 반복 드랍이 확인돼서 전환마다 직접 찍어봄 */
/* 2026-09-07 — 통계/설정/로그 탭 콘텐츠는 이제 실제 탭이 아니라 팝업(open_*_popup)이라,
 * 탭바 클릭으로 인덱스가 바뀌어도 즉시 0(상황판)으로 되돌리고 대신 팝업을 염. 같은 이벤트
 * 사이클 안에서 set_active(0)을 호출해 시각적 깜빡임 없이 처리됨(LVGL이 다음 프레임에
 * 한번에 그림) */
/* 2026-09-08(사용자 재설계) — 진짜 탭전환: 떠나는 탭의 콘텐츠는 지우고(teardown_*_tab),
 * 들어가는 탭의 콘텐츠를 그 자리에 지음(build_*_tab). 상황판(인덱스 0)은 항상 상주라
 * 대상에서 제외 */
/* 2026-09-08(사용자 지시 — "네트워크는 누르면 STA인 경우 wiFi scan이 나오면 좋겠고") —
 * STA 모드면 WiFi 스캔 팝업을 바로 열고(cb_network_find_btn 재사용), AP 모드면 스캔할
 * 대상이 없으므로 설정 팝업(네트워크 행)을 염 */
static void cb_network_ctrl_tap(lv_event_t *e)
{
    if (!device_config_get_wifi_ap_mode()) {
        cb_network_find_btn(e);
        return;
    }
    cb_settings_btn_tap(e);
}

/* 2026-09-28(진단 — 첫 캠 연결 때 내부 RAM -17.5K 추적) — 주기 UI 타이머를 감싸서 한 번 실행에
 * 내부 RAM이 크게 변하면 D 로그(memdiag.h) */
#define MEMDIAG_TIMER_WRAP(fn)     static void fn##_md(lv_timer_t *t) { MEMDIAG_BEGIN(); fn(t); MEMDIAG_END(TAG, "timer " #fn); }
MEMDIAG_TIMER_WRAP(refresh_clock)
MEMDIAG_TIMER_WRAP(refresh_bridge_health)
MEMDIAG_TIMER_WRAP(error_poll_tick)
MEMDIAG_TIMER_WRAP(refresh_sensor_list)
MEMDIAG_TIMER_WRAP(refresh_camera_list)
MEMDIAG_TIMER_WRAP(refresh_dashboard)
MEMDIAG_TIMER_WRAP(refresh_stats_page)
MEMDIAG_TIMER_WRAP(refresh_log_box)

void ui_init(void)
{
    lv_demo_widgets_components_init();  /* profile/analytics가 쓰는 공용 스타일/폰트 초기화 */

    /* 판넬 JPEG 디코드 버퍼 — 부팅 시 한 번만 잡고 계속 재사용(위 s_photo_jpeg_buf
     * 선언부 주석 참고) */
    ESP_LOGD(TAG, "INIT free PSRAM(after font load)=%u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    s_photo_jpeg_buf = jpeg_calloc_align(PHOTO_PANEL_BUF_CAP, 16);
    if (s_photo_jpeg_buf) {
        ESP_LOGD(TAG, "INIT panel_buf=OK free PSRAM=%u", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    } else {
        ESP_LOGE(TAG, "Panel decode buffer alloc failed (%u bytes)", (unsigned)PHOTO_PANEL_BUF_CAP);
        ui_log_add_err(UI_ERR_PANEL_BUF_ALLOC, "Panel buffer alloc failed - photo preview unavailable");
    }

    s_current_list = heap_caps_malloc(sizeof(photo_storage_item_t) * PHOTO_LIST_PAGE_SIZE,
                                       MALLOC_CAP_SPIRAM);
    if (!s_current_list) {
        ESP_LOGE(TAG, "Photo list buffer alloc failed - list unavailable");
    }


    s_dash_nodes      = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    s_dash_nodes_prev = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    s_camera_nodes      = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    s_camera_nodes_prev = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    s_sensor_nodes      = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    s_sensor_nodes_prev = heap_caps_malloc(sizeof(node_hub_node_t) * NODE_HUB_MAX_NODES, MALLOC_CAP_SPIRAM);
    if (!s_dash_nodes || !s_dash_nodes_prev || !s_camera_nodes || !s_camera_nodes_prev ||
        !s_sensor_nodes || !s_sensor_nodes_prev) {
        ESP_LOGE(TAG, "Node tracking buffer alloc failed - dashboard/camera/sensor lists unavailable");
    }

    /* 2026-09-08(사용자 재설계 — "UI를 완전히 바꾸려고 해... 단일 화면") — lv_tabview 자체를
     * 없애고 주화면(구 상황판) 하나만 상주하는 화면 구조로 전환. 통계/설정은 상단바의
     * 버튼으로 여는 전체화면 팝업이 됨(아래 build_stats_popup/build_option_popup) */
    s_main_screen = lv_obj_create(lv_screen_active());
    lv_obj_remove_style_all(s_main_screen);
    lv_obj_set_size(s_main_screen, LV_PCT(100), LV_PCT(100));
    lv_obj_set_flex_flow(s_main_screen, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_bg_color(s_main_screen, lv_palette_lighten(LV_PALETTE_GREY, 2), 0);
    lv_obj_set_style_bg_opa(s_main_screen, LV_OPA_COVER, 0);

    /* 상단바 — 구 tab_bar 자리(로고/시계) 재구성. 높이는 버튼/아이콘 크기에 맞춰 자연스럽게
     * 정해짐(구 75px 고정보다 낮아짐, 로고 이미지가 빠지고 아이콘들이 표준 버튼 높이로
     * 통일되므로) */
    s_top_bar = lv_obj_create(s_main_screen);
    lv_obj_set_size(s_top_bar, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_top_bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_top_bar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_hor(s_top_bar, 12, 0);
    lv_obj_set_style_pad_ver(s_top_bar, 6, 0);
    lv_obj_set_style_border_width(s_top_bar, 0, 0);
    lv_obj_set_style_radius(s_top_bar, 0, 0);

    /* 2026-09-08(사용자 재수정 지시 — "상단바 순서를 로고 - 공백 - 시간-네트워크-상태-
     * Settings로") — 로고만 단독 좌측, 나머지는 전부 우측 클러스터 */
    /* 2026-09-29(사용자 설계) — 로고 옆 화면 끄기 아이콘 — 상단바는 양끝 정렬이라 로고와 아이콘을 왼쪽 묶음 하나로 */
    lv_obj_t *top_bar_left = lv_obj_create(s_top_bar);
    lv_obj_set_size(top_bar_left, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(top_bar_left, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_bar_left, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(top_bar_left, 0, 0);
    lv_obj_set_style_pad_column(top_bar_left, 16, 0);
    lv_obj_set_style_border_width(top_bar_left, 0, 0);
    lv_obj_set_style_bg_opa(top_bar_left, LV_OPA_TRANSP, 0);

    s_logo_title = lv_label_create(top_bar_left);
    lv_label_set_text(s_logo_title, ui_str(STR_LOGO_TITLE));
    /* 2026-09-08(사용자 지시 — "폰트는 볼드(가능하면)에 크기가 좀 더 컸으면", "메모리
     * 더먹으면 안먹는 쪽으로") — 볼드 폰트 테이블을 새로 켜면 플래시가 더 드니 크기만 키움 */
    lv_obj_set_style_text_font(s_logo_title, ui_font_get(UI_FONT_SIZE_24), 0);

    lv_obj_t *screen_off_icon = lv_label_create(top_bar_left);
    lv_label_set_text(screen_off_icon, LV_SYMBOL_EYE_CLOSE);
    lv_obj_set_style_text_font(screen_off_icon, &lv_font_montserrat_24, 0);  /* 기호 글리프는 Montserrat에만 있음 */
    lv_obj_set_style_pad_all(screen_off_icon, 6, 0);
    lv_obj_add_flag(screen_off_icon, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(screen_off_icon, 10);
    lv_obj_add_event_cb(screen_off_icon, cb_screen_off_icon, LV_EVENT_CLICKED, NULL);

    /* 2026-10-23(사용자 설계) — 화면 잠금 아이콘 옆, 같은 크기의 SD 꺼내기 아이콘 */
    s_sd_eject_icon = lv_label_create(top_bar_left);
    lv_label_set_text(s_sd_eject_icon, LV_SYMBOL_EJECT);
    lv_obj_set_style_text_font(s_sd_eject_icon, &lv_font_montserrat_24, 0);
    lv_obj_set_style_pad_all(s_sd_eject_icon, 6, 0);
    lv_obj_add_flag(s_sd_eject_icon, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_ext_click_area(s_sd_eject_icon, 10);
    lv_obj_add_event_cb(s_sd_eject_icon, cb_sd_eject_icon, LV_EVENT_CLICKED, NULL);
    s_sd_eject_normal_color = lv_obj_get_style_text_color(screen_off_icon, LV_PART_MAIN);
    sd_eject_icon_update();

    /* 2026-11-23(사용자 결정 — PIN 잠금) — SD 꺼내기 아이콘 옆 수동 잠금 아이콘 */
    create_lock_icon(top_bar_left, s_sd_eject_normal_color);

    lv_obj_t *top_bar_right = lv_obj_create(s_top_bar);
    lv_obj_set_size(top_bar_right, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(top_bar_right, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(top_bar_right, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(top_bar_right, 0, 0);
    lv_obj_set_style_pad_column(top_bar_right, 10, 0);
    lv_obj_set_style_border_width(top_bar_right, 0, 0);

    /* 2026-09-08(사용자 수정 지시 — "지금 단추가 다 라운드스퀘어잖아... 직사각형 짙은
     * 회색배경에 흰글씨였어") — 다른 버튼들(둥근모서리)과 구분되는 눌림 표시. 시간/네트워크
     * 둘 다 같은 헬퍼로 만듦 */
    s_time_ctrl_label = lv_label_create(top_bar_right);
    style_inverted_control(s_time_ctrl_label);
    lv_obj_add_flag(s_time_ctrl_label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_time_ctrl_label, cb_settime_btn, LV_EVENT_CLICKED, NULL);
    /* 2026-09-09(사용자 지적 — "시간표시 역상 크기가 시간 숫자에 따라 크기가 변하지
     * 않게") — Montserrat 숫자는 자간이 고정폭이 아니라("1"이 "8"보다 좁음), 매초 자릿수
     * 조합이 바뀌면서 라벨(자동폭)이 미세하게 늘었다 줄었다 함. "8"이 숫자 중 가장 넓은
     * 편이라("88:88:88") 그걸로 실측해서 그 폭으로 고정 + 가운데 정렬(실제 표시는 다음
     * refresh_clock() 틱에서 바로 진짜 시각으로 덮어써짐) */
    lv_label_set_text(s_time_ctrl_label, "88:88:88");
    lv_obj_update_layout(s_time_ctrl_label);
    /* 2026-09-09(사용자 지적 — "22:45:00 쯤이 되면 폭을 넘어서 가끔 두줄로 나옴") — 실측폭
     * 그대로 쓰면 특정 자릿수 조합에서 여유가 없어 순간적으로 줄바꿈됨. 여유값 추가 */
    lv_obj_set_width(s_time_ctrl_label, lv_obj_get_width(s_time_ctrl_label) + 12);
    lv_obj_set_style_text_align(s_time_ctrl_label, LV_TEXT_ALIGN_CENTER, 0);

    /* 네트워크 컨트롤 — AP/STA + SSID(가능하면), 탭하면: STA=WiFi 스캔 직접, AP=설정 팝업.
     * 2026-09-08(사용자 지시 — 폭 부족 대비) — 긴 SSID는 말줄임 */
    s_network_ctrl_label = lv_label_create(top_bar_right);
    style_inverted_control(s_network_ctrl_label);
    lv_label_set_long_mode(s_network_ctrl_label, LV_LABEL_LONG_DOT);
    lv_obj_set_width(s_network_ctrl_label, LV_SIZE_CONTENT);
    lv_obj_set_style_max_width(s_network_ctrl_label, 220, 0);
    lv_obj_add_flag(s_network_ctrl_label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_network_ctrl_label, cb_network_ctrl_tap, LV_EVENT_CLICKED, NULL);

    refresh_clock(NULL);  /* 첫 타이머 tick 전까지 빈 채로 안 보이게 즉시 한 번 채움 */
    lv_timer_create(refresh_clock_md, 1000, NULL);
    screen_power_init();  /* 2026-09-29 — 화면 자동 꺼짐(터치는 ui_init 전에 이미 등록됨, main.c) */
    pin_lock_init();      /* 2026-11-23 — PIN 잠금(PIN이 없으면 등록 화면). web_auth_init은 main.c에서 UI보다 먼저 */
    lv_timer_create(refresh_bridge_health_md, 1000, NULL);     /* 2026-09-26(설계 6단계) — 브 응답 없음 경고 */

    /* 2026-09-08(사용자 지시 — "상단바 통계 버튼을 없애고, 센서 판넬 Sensor 역상을 누르면
     * 열리게", "순서를... 시간-네트워크-상태-Settings로") — 통계 버튼 제거(빈 자리는 그냥
     * 둠), 상태아이콘이 Settings보다 먼저 오도록 순서 유지 */
    /* 상태 아이콘(정상/경고/에러) — 3개 다 만들어두고 상태에 맞는 것만 보임(구 로고/경고
     * 아이콘 이진 토글과 같은 패턴, 3단계로 확장). 전부 같은 크기(버튼 높이 기준) */
    lv_obj_t *status_icon_box = lv_obj_create(top_bar_right);
    lv_obj_remove_style_all(status_icon_box);
    lv_obj_set_size(status_icon_box, 32, 32);
    lv_obj_add_flag(status_icon_box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(status_icon_box, cb_logo_warning_tap, LV_EVENT_CLICKED, NULL);

    /* 2026-09-08(사용자 지시 — "내가 생각한건 리프레시 모양의 회전하는 화살표 모양이었는데"
     * → 정지 상태로, 크기는 경고/에러 아이콘과 동일하게) */
    s_status_normal = lv_label_create(status_icon_box);
    lv_obj_center(s_status_normal);
    lv_label_set_text(s_status_normal, LV_SYMBOL_REFRESH);
    lv_obj_set_style_text_font(s_status_normal, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(s_status_normal, lv_palette_main(LV_PALETTE_GREEN), 0);

    s_status_warning = lv_label_create(status_icon_box);
    lv_obj_center(s_status_warning);
    lv_obj_add_flag(s_status_warning, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_status_warning, LV_SYMBOL_WARNING);
    lv_obj_set_style_text_font(s_status_warning, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(s_status_warning, lv_color_hex(0xFFCC00), 0);

    /* 2026-09-19(사용자 지적 — "에러 아이콘이 X 인데, 이게 창 닫기랑 유사해서") — 빨간
     * 원+흰색 X(닫기 심볼과 혼동됨)를 Normal/Warning과 같은 구조(라벨 하나, 심볼만 다름)의
     * 빨간 경고 삼각형으로 교체. 내장 심볼 폰트엔 진입금지(원+사선) 글리프가 없어서
     * LV_SYMBOL_WARNING을 재사용 — Warning(노랑)과 형태는 같지만 색으로 심각도를 구분 */
    s_status_error = lv_label_create(status_icon_box);
    lv_obj_center(s_status_error);
    lv_obj_add_flag(s_status_error, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_status_error, LV_SYMBOL_WARNING);
    lv_obj_set_style_text_font(s_status_error, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(s_status_error, lv_palette_main(LV_PALETTE_RED), 0);

    s_settings_btn = lv_button_create(top_bar_right);
    lv_obj_add_event_cb(s_settings_btn, cb_settings_btn_tap, LV_EVENT_CLICKED, NULL);
    s_settings_btn_lbl = lv_label_create(s_settings_btn);
    lv_label_set_text(s_settings_btn_lbl, ui_str(STR_TAB_OPTION));
    lv_obj_set_style_text_font(s_settings_btn_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_timer_create(error_poll_tick_md, 200, NULL);

    /* 주화면 — 판넬 3개(요약/측정기/카메라), 1초마다 연결 상태 반영 */
    lv_obj_t *dashboard_page = lv_obj_create(s_main_screen);
    lv_obj_set_flex_grow(dashboard_page, 1);
    lv_obj_set_width(dashboard_page, LV_PCT(100));
    lv_obj_set_flex_flow(dashboard_page, LV_FLEX_FLOW_COLUMN);
    /* 기본 테마 패딩(이 화면 DISP_LARGE 버킷 PAD_DEF=20px)이 판넬-화면 가장자리 간격과
     * 판넬 사이 세로 간격 둘 다에 그대로 쓰이고 있었음 — 절반(10px)로 줄임(2026-08-09,
     * 사용자 지시. 오른쪽은 스크롤바가 이미 자리를 차지해서 왼쪽만 특히 신경써 달라고
     * 했지만 좌우 대칭이 자연스러워서 pad_hor로 양쪽 다 줄임 — list_panel의 기존 10px
     * 축소와 같은 값) */
    lv_obj_set_style_pad_hor(dashboard_page, 5, 0);  /* screen-edge gap 추가로 절반(2026-08-09) */
    lv_obj_set_style_pad_row(dashboard_page, 5, 0);  /* inter-panel gap 추가로 절반(2026-08-09) */
    /* 탭바↔첫 판넬 사이 세로 간격 — page 자신의 pad_top(기본값 20, 지금까지 미조정)을
     * 좌우와 같은 비율로 절반. 판넬 자체 내부 padding은 안 건드림(2026-08-09) */
    lv_obj_set_style_pad_top(dashboard_page, 5, 0);  /* 추가로 절반(2026-08-09) */
    /* 페이지 배경을 기본테마 밝은 회색(lighten 4)보다 한 단계 어둡게(2026-08-09, 사용자 지시) */
    lv_obj_set_style_bg_color(dashboard_page, lv_palette_lighten(LV_PALETTE_GREY, 2), 0);
    lv_obj_set_style_bg_opa(dashboard_page, LV_OPA_COVER, 0);

    lv_obj_t *summary_box = create_dashboard_panel(dashboard_page, STR_PANEL_SUMMARY, 0);
    /* 2026-08-21 — 요약 맨 윗줄에 웹 대시보드 접속 URL(사용자 지시). IP를 아직 못 받았으면
     * refresh_dashboard()가 숨김 처리함(빈 문자열 반환 시).
     * 2026-09-09(사용자 지적 — "Web : 까지는 밑줄 치지 마") — "Web " 접두문구와 URL을
     * 별도 라벨로 분리, 접두문구는 평범한 텍스트로 두고 URL 라벨에만 파란색+밑줄+클릭 적용 */
    /* 2026-09-09(사용자 지시 — "웹과 메모리도 한 줄로 넣을 수 있으면") — Web(조건부 숨김)과
     * Memory(항상 표시)를 한 줄에 나란히. Web 부분만 숨겨야 하므로 s_web_row는 그대로
     * 유지하고, 이걸 감싸는 상위 row(summary_top_row)에 Memory 라벨을 형제로 추가 —
     * s_web_row가 숨겨져도(IP 없음) flex가 그 공간을 안 차지해서 Memory만 남음 */
    /* 2026-09-10(사용자 지시 — "웹, 스토리지를 하나의 박스로 감싸는 게 낫겠다" ->
     * "웹 메모리(1줄) 스토리지(1줄)") — Web/Memory 행과 Storage 행을 한 박스(세로 2줄)로
     * 묶음. pad_all(10)을 이 바깥 박스로 옮기고, 안쪽 summary_top_row는 pad_all(0)+
     * pad_column(12)만 유지 — Memory/humidity 정렬 계산(바깥+안쪽 pad_all 합 = 기존 10)은
     * 그대로 보존됨 */
    lv_obj_t *summary_top_box = lv_obj_create(summary_box);
    lv_obj_set_size(summary_top_box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(summary_top_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(summary_top_box, 0, 0);
    lv_obj_set_style_pad_all(summary_top_box, 10, 0);

    lv_obj_t *summary_top_row = lv_obj_create(summary_top_box);
    lv_obj_set_size(summary_top_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(summary_top_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(summary_top_row, 0, 0);
    lv_obj_set_style_pad_all(summary_top_row, 0, 0);
    lv_obj_set_style_pad_column(summary_top_row, 12, 0);

    /* 2026-09-09 — 예전엔 Web 텍스트 길이와 무관하게 Memory가 절반 지점부터 시작하도록 고정
     * 50% 폭을 썼는데, summary_sub_row의 두 박스는 flex_grow(1)이라 폭 계산 방식이 달라서
     * (flex_grow는 간격을 뺀 나머지를 반으로 나눔, 고정 50%는 간격을 안 뺌) 미세하게
     * 어긋났음. summary_sub_row와 동일하게 flex_grow(1)로 바꿔 정렬 기준을 통일 */
    s_web_row = lv_obj_create(summary_top_row);
    lv_obj_set_height(s_web_row, LV_SIZE_CONTENT);
    lv_obj_set_flex_grow(s_web_row, 1);
    lv_obj_set_flex_flow(s_web_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(s_web_row, 0, 0);
    lv_obj_set_style_pad_all(s_web_row, 0, 0);
    lv_obj_add_flag(s_web_row, LV_OBJ_FLAG_HIDDEN);

    s_web_prefix_label = lv_label_create(s_web_row);
    lv_obj_set_style_text_font(s_web_prefix_label, ui_font_get(UI_FONT_SIZE_18), 0);
    /* 2026-09-09(사용자 지적 — "Web에는 콜론이 빠졌어") — 여기(부팅 시 실제로 그려지는
     * 곳)를 안 고치고 refresh_lang_texts() 쪽만 고쳤던 실수. 두 곳 다 동일 포맷이어야 함 */
    lv_label_set_text_fmt(s_web_prefix_label, "%s: ", ui_str(STR_LABEL_WEB));

    /* 2026-09-08(사용자 재설계 — "요약의 웹 주소를 링크표시(파란색, 밑줄)로 바꿔서 클릭하면
     * 뜨게 해") — 로고가 없어지면서 QR 팝업 트리거를 여기로 옮김(cb_logo_title_tap 재사용) */
    s_web_url_label = lv_label_create(s_web_row);
    lv_obj_set_style_text_font(s_web_url_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(s_web_url_label, lv_palette_main(LV_PALETTE_BLUE), 0);
    lv_obj_set_style_text_decor(s_web_url_label, LV_TEXT_DECOR_UNDERLINE, 0);
    lv_obj_add_flag(s_web_url_label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_web_url_label, cb_logo_title_tap, LV_EVENT_CLICKED, (void *)0);   /* 2026-12-01 — 로컬 QR */
    /* 2026-12-01(사용자 결정) — 로컬은 "로컬 <IP>"라 짧음 → 내용 폭. 같은 줄 뒤에 " · 인터넷" 링크(인터넷 QR).
     * (10-03의 "넘치면 ..." 처리는 바깥 주소가 길 때였음 — 이제 줄에 긴 주소가 없음) */
    lv_obj_t *web_sep = lv_label_create(s_web_row);
    lv_obj_set_style_text_font(web_sep, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(web_sep, " / ");   /* 가운뎃점(·)은 글꼴에서 깨짐(사용자 12-01 실기) */
    s_web_net_label = lv_label_create(s_web_row);
    lv_obj_set_style_text_font(s_web_net_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(s_web_net_label, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_label_set_text(s_web_net_label, "");
    lv_obj_add_event_cb(s_web_net_label, cb_logo_title_tap, LV_EVENT_CLICKED, (void *)1);   /* 인터넷 QR */
    lv_obj_clear_flag(s_web_row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(summary_top_row, LV_OBJ_FLAG_SCROLLABLE);

    /* 2026-08-21 — 여유 메모리 상시 표시(사용자 지시) — refresh_dashboard()가 매 틱 텍스트를
     * 채움, 웹 URL과 달리 항상 값이 있어서 숨김 처리 없음. 2026-09-09부터 Web과 한 줄
     * (summary_top_row의 형제) */
    s_mem_status_label = lv_label_create(summary_top_row);
    lv_obj_set_flex_grow(s_mem_status_label, 1);
    lv_obj_set_style_text_font(s_mem_status_label, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-09-10(사용자 설계 — "CNTL 메모리 밑에 SD 용량도 표시... Storage[%(Remain MB)]:
     * Picture xx(yy) / Measure zz(kk) / Total aa(bb)") — Memory 바로 아래 새 줄. 단위(%,
     * MB)는 앞 괄호 라벨 한 번만 쓰고 값 뒤에는 반복 안 함(사용자 지시).
     * 2026-09-10(사용자 지시 — "웹 메모리(1줄) 스토리지(1줄)") — summary_top_box의 둘째 줄
     * (summary_top_row의 형제) */
    /* 2026-10-18(보릴 6단계, 사용자 설계) — 웹 줄 아래: 브릿지1·2의 채널과 상태. 위 줄(웹 | 메모리)과 같은 두 칸 — 칸마다 flex_grow(1),
     * 간격 12(summary_top_row와 같음) */
    lv_obj_t *bridge_row = lv_obj_create(summary_top_box);
    lv_obj_set_size(bridge_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(bridge_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(bridge_row, 0, 0);
    lv_obj_set_style_pad_all(bridge_row, 0, 0);
    lv_obj_set_style_pad_column(bridge_row, 12, 0);
    lv_obj_clear_flag(bridge_row, LV_OBJ_FLAG_SCROLLABLE);
    for (int b = 0; b < CAN_BRIDGE_MAX_BRIDGES; b++) {
        s_bridge_status_label[b] = lv_label_create(bridge_row);
        lv_obj_set_flex_grow(s_bridge_status_label[b], 1);
        lv_obj_add_flag(s_bridge_status_label[b], LV_OBJ_FLAG_CLICKABLE);   /* 2026-11-18 — 누르면 번호·MAC·다시 정하기 */
        lv_obj_add_event_cb(s_bridge_status_label[b], cb_bridge_row_tap, LV_EVENT_CLICKED, (void *)(intptr_t)b);
        lv_obj_set_style_text_font(s_bridge_status_label[b], ui_font_get(UI_FONT_SIZE_18), 0);
        lv_label_set_text(s_bridge_status_label[b], "");
    }

    s_storage_status_label = lv_label_create(summary_top_box);
    lv_obj_set_style_text_font(s_storage_status_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_storage_status_label, "");
    /* 2026-09-11(사용자 지시 — "상태버튼을 눌러서 조치하라고 문구 표시") — 조치는 상태
     * 아이콘(cb_logo_warning_tap) 쪽으로 일원화, 이 라벨 자체는 더 이상 탭 대상 아님.
     * 2026-09-11(사용자 지시 — "SD: 빼고만 빨간색으로 해") — #RRGGBB 텍스트# 인라인
     * 문법을 쓰려면 반드시 이걸 켜야 함(전에 이걸 빠뜨려서 "#ff0000 ..." 이 그대로
     * 문자로 찍혔던 버그가 있었음, 이번엔 잊지 않음) */
    lv_label_set_recolor(s_storage_status_label, true);

    s_flash_usage_label = lv_label_create(summary_top_box);   /* 2026-10-15 — 내부 플래시 영역별 사용량 */
    lv_obj_set_style_text_font(s_flash_usage_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_flash_usage_label, "");

    /* 2026-09-16(SR/Power Control, 순수 대화로 설계) — Summary와 Sensor 사이. Sens/CAM과
     * 달리 페어링 목록이 아니라 콘 고정 GPIO 2개라 항상 2행 — Sensor 판넬처럼 매 틱 재구성할
     * 필요 없이 여기서 딱 한 번 만들고, refresh_power_control_panel()이 텍스트/색만 갱신 */
    lv_obj_t *power_box = create_dashboard_panel(dashboard_page, STR_PANEL_POWER_CONTROL, 3);
    lv_obj_t *power_list = lv_obj_create(power_box);
    lv_obj_set_size(power_list, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(power_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(power_list, 0, 0);
    lv_obj_set_style_bg_opa(power_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(power_list, 0, 0);
    lv_obj_set_style_pad_row(power_list, 10, 0);
    /* 2026-10-18(보릴 6단계, 사용자 설계) — 원격릴레이를 맨 위에. 전원 아이콘 옆에 신호 세기(센스·캠과 같은 아이콘), 보드 릴레이는 같은
     * 폭의 빈칸을 둬서 이름 글자 시작을 맞춤 */
    /* 2026-11-18(사용자 결정) — 로컬(콘 출력 2개, 늘 있음) 다음 원격(연결된 자리만 줄, 대기 기기는 센스처럼 대기 줄). 소제목으로 나눔 */
    for (int i = 0; i < POWER_RELAY_COUNT; i++) {
        if (i == 0 || i == POWER_RELAY_REMOTE_FIRST) {
            lv_obj_t *sub = lv_label_create(power_list);
            lv_label_set_text(sub, ui_str(i == 0 ? STR_POWER_LOCAL : STR_POWER_REMOTE));
            lv_obj_set_style_text_font(sub, ui_font_get(UI_FONT_SIZE_12), 0);
            lv_obj_add_style(sub, &style_text_muted, 0);
            if (i == POWER_RELAY_REMOTE_FIRST) { s_power_remote_title = sub; lv_obj_add_flag(sub, LV_OBJ_FLAG_HIDDEN); }
        }
        lv_obj_t *row = lv_obj_create(power_list);
        s_power_dash_row[i] = row;
        if (power_relay_is_remote(i)) lv_obj_add_flag(row, LV_OBJ_FLAG_HIDDEN);   /* 연결된 자리만 보임(refresh) */
        lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);
        lv_obj_set_style_pad_all(row, 0, 0);
        lv_obj_set_style_pad_ver(row, 8, 0);  /* Sensor/Camera 판넬과 동일(2026-09-15 통일) */
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_column(row, 8, 0);
        lv_obj_clear_flag(row, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(row, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_user_data(row, (void *)(uintptr_t)i);
        lv_obj_add_event_cb(row, cb_power_dash_row_clicked, LV_EVENT_CLICKED, NULL);
        lv_obj_set_style_bg_color(row, lv_palette_main(LV_PALETTE_GREY), LV_STATE_PRESSED);
        lv_obj_set_style_bg_opa(row, LV_OPA_30, LV_STATE_PRESSED);

        /* 2026-09-17(사용자 지시 — "On, Off를 센서 와이파이처럼 시각적으로... 전원 심볼") —
         * 텍스트("On"/"Off") 대신 LV_SYMBOL_POWER 아이콘을 색으로 구분(초록=On/회색=Off,
         * 기존 텍스트 색 컨벤션 그대로 재사용).
         * 2026-09-18(Manual Override, 사용자 설계 — "온오프 아이콘을 클릭 -> 팝업") — 이
         * 아이콘을 별도 탭 대상으로 만듦. LVGL9는 LV_OBJ_FLAG_EVENT_BUBBLE을 명시적으로
         * 안 켜면 자식 이벤트가 부모로 안 올라가므로(lv_obj.h 확인), 여기 안 켜면 행 전체
         * 클릭(설정 팝업 열기)과 자동으로 안 섞임 — 별도 처리 불필요. 탭 영역 확보용으로
         * 역상 컨트롤과 동일한 패딩만 추가(색은 아래서 계속 토글하므로 배경색은 안 씀) */
        /* 2026-10-18(사용자 지시) — 신호 세기를 왼쪽, 전원 아이콘을 오른쪽에, 둘 사이는 붙임(행의 칸 간격을 음수 여백으로 상쇄,
         * 전원 아이콘 왼쪽 안쪽 여백도 뺌). 보드 릴레이는 신호 자리에 같은 폭(28) 빈칸 — 이름 시작이 원격릴레이와 맞음 */
        lv_obj_t *sig_slot;
        if (power_relay_is_remote(i)) {
            sig_slot = create_signal_widget(row);
            s_power_dash_row_signal[i] = sig_slot;
        } else {
            sig_slot = lv_obj_create(row);
            lv_obj_remove_style_all(sig_slot);
            lv_obj_set_size(sig_slot, 28, 16);
        }
        lv_obj_set_style_margin_left(sig_slot, 4, 0);
        lv_obj_set_style_margin_right(sig_slot, -8, 0);

        lv_obj_t *status = lv_label_create(row);
        lv_obj_set_style_text_font(status, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_pad_left(status, 4, 0);
        lv_obj_set_style_pad_right(status, 8, 0);
        /* 2026-11-14 — 아이콘 따로 누르기(Manual Override)를 뺄 때 남은 위아래 여백·CLICKABLE을 지움: 줄이 Sensor보다 넓었고, 아이콘을
         * 누르면 줄의 설정 팝업도 안 열렸음 */
        lv_label_set_text(status, LV_SYMBOL_POWER);
        s_power_dash_row_status[i] = status;

        lv_obj_t *label = lv_label_create(row);
        lv_obj_set_style_text_font(label, ui_font_get(UI_FONT_SIZE_18), 0);
        s_power_dash_row_label[i] = label;

        /* 2026-09-17(사용자 지시 — "센서처럼 설정된 값이 나열되야되") */
        lv_obj_t *value = lv_label_create(row);
        lv_obj_set_flex_grow(value, 1);
        lv_obj_set_style_text_font(value, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_text_align(value, LV_TEXT_ALIGN_RIGHT, 0);
        s_power_dash_row_value[i] = value;

        lv_obj_t *chevron = lv_label_create(row);
        lv_label_set_text(chevron, ">");
        lv_obj_set_style_text_font(chevron, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_add_style(chevron, &style_text_muted, 0);

        if (!s_power_dash_txt) s_power_dash_txt = heap_caps_calloc(1, sizeof(*s_power_dash_txt), MALLOC_CAP_SPIRAM);
        if (s_power_dash_txt) s_power_dash_txt->last[i][0] = '\0';
    }
    /* 2026-11-18 — 대기 중인 원격 기기(센스 판넬의 대기 줄과 같음 — 누르면 같은 연결 확인창) */
    s_power_wait_list = lv_list_create(power_list);
    lv_obj_set_size(s_power_wait_list, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_add_flag(s_power_wait_list, LV_OBJ_FLAG_HIDDEN);
    s_power_wait_count_prev = -1;

    /* 2026-09-15(사용자 지시 — "주화면에서 현재 4계열 표시를 없애고... 바탕판넬도"[제거]) —
     * Summary의 온도/습도/CO2/암모니아 실시간값 + 회색 배경 패널을 통째로 제거. 이유:
     * 장치가 늘면 "어느 장치 값인지" 모호해지는 문제(오늘 Stats 쪽에서 겪은 것과 동일) —
     * 개별 기기 현재값은 Sensor 판넬 행(기기당 하나, 자연스럽게 스케일링)으로 이관 */
    lv_obj_t *sensor_box = create_dashboard_panel(dashboard_page, STR_GROUP_SENSOR, 1);
    /* 2026-09-08(사용자 지시 — "센서 판넬 제목 Sensor를... 역상으로", "센서 판넬 Sensor
     * 역상을 누르면 열리게") — 통계는 전부 센서 데이터라 진입점을 여기로 옮김 */
    style_inverted_control(s_dash_title[1]);
    lv_obj_add_flag(s_dash_title[1], LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_dash_title[1], cb_stats_btn_tap, LV_EVENT_CLICKED, NULL);
    s_sensor_empty = lv_label_create(sensor_box);
    lv_label_set_text(s_sensor_empty, ui_str(STR_PANEL_NO_SENSOR));
    lv_obj_set_style_text_font(s_sensor_empty, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-09-08(연결 기능 주화면 이관) — "연결됨" 목록(s_summary_list와 동일 스타일).
     * 2026-09-09(사용자 지시 — "connected 표기는 필요 없어 보여") — 표제 라벨 제거, 목록
     * 자체(이름+상태+신호+배터리 행)만으로 충분 */
    s_sensor_dash_list = lv_obj_create(sensor_box);
    lv_obj_set_size(s_sensor_dash_list, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_sensor_dash_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_sensor_dash_list, 0, 0);
    lv_obj_set_style_bg_opa(s_sensor_dash_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_sensor_dash_list, 0, 0);
    lv_obj_set_style_pad_row(s_sensor_dash_list, 10, 0);
    lv_obj_add_flag(s_sensor_dash_list, LV_OBJ_FLAG_HIDDEN);  /* 초기값: 연결된 센서 없음 */

    /* "대기중" 목록 — 설정탭 sensor_group_box에 있던 것을 그대로 이관(위젯/타이머/새로고침
     * 함수 재사용, retarget만) */
    lv_obj_t *sensor_pending_row = lv_obj_create(sensor_box);
    lv_obj_set_size(sensor_pending_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(sensor_pending_row, 0, 0);
    lv_obj_set_style_pad_all(sensor_pending_row, 0, 0);
    s_sensor_pending_lbl = lv_label_create(sensor_pending_row);
    lv_label_set_text(s_sensor_pending_lbl, ui_str(STR_LABEL_PENDING));
    lv_obj_set_style_text_font(s_sensor_pending_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_style(s_sensor_pending_lbl, &style_text_muted, 0);
    lv_obj_add_flag(s_sensor_pending_lbl, LV_OBJ_FLAG_HIDDEN);  /* 초기값: 대기중인 센서 없음 */
    s_sensor_list = lv_list_create(sensor_box);
    lv_obj_set_size(s_sensor_list, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_add_flag(s_sensor_list, LV_OBJ_FLAG_HIDDEN);
    s_sensor_list_timer = lv_timer_create(refresh_sensor_list_md, 1000, NULL);

    lv_obj_t *camera_box = create_dashboard_panel(dashboard_page, STR_GROUP_CAMERA, 2);
    s_camera_box = camera_box;
    /* 2026-11-26(사용자 지시 — 웹과 같게) — 요약(개발용 시스템 상태)은 맨 아래. 만드는 순서는 그대로 두고(요약 위젯을 다른 판넬이
     * 참조할 수 있음) 자리만 옮김. 주화면 판넬은 이 카메라 판넬이 마지막 */
    lv_obj_move_to_index(summary_box, -1);
    /* 2026-09-08(카메라 팝업 추출), 2026-09-22(사용자 지시로 회색/탭불가 로직 제거) —
     * 센서판넬 제목(s_dash_title[1])과 동일 원칙: 연결 대수와 무관하게 항상 클릭 가능 */
    style_inverted_control(s_dash_title[2]);
    lv_obj_add_flag(s_dash_title[2], LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_dash_title[2], cb_camera_btn_tap, LV_EVENT_CLICKED, NULL);
    s_camera_empty = lv_label_create(camera_box);
    lv_label_set_text(s_camera_empty, ui_str(STR_PANEL_NO_CAMERA));
    lv_obj_set_style_text_font(s_camera_empty, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-09-08(카메라 팝업 추출) — 팝업이 닫혀있는 평상시 주화면에 남는 "연결된 카메라"
     * 목록. s_summary_list와 완전히 같은 스타일(요약판넬과 통일).
     * 2026-09-09(사용자 지시 — "connected 표기는 필요 없어 보여") — 표제 라벨 제거 */
    s_camera_dash_list = lv_obj_create(camera_box);
    lv_obj_set_size(s_camera_dash_list, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_camera_dash_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_camera_dash_list, 0, 0);
    lv_obj_set_style_bg_opa(s_camera_dash_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_camera_dash_list, 0, 0);
    lv_obj_set_style_pad_row(s_camera_dash_list, 10, 0);
    lv_obj_add_flag(s_camera_dash_list, LV_OBJ_FLAG_HIDDEN);  /* 초기값: 연결된 CAM 없음 */

    /* 2026-09-08(연결 기능 주화면 이관) — "대기중" 목록, 설정탭 camera_group_box에 있던
     * 것을 그대로 이관(위젯/타이머/새로고침 함수 재사용, retarget만) */
    lv_obj_t *camera_pending_row = lv_obj_create(camera_box);
    lv_obj_set_size(camera_pending_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(camera_pending_row, 0, 0);
    lv_obj_set_style_pad_all(camera_pending_row, 0, 0);
    s_camera_pending_lbl = lv_label_create(camera_pending_row);
    lv_label_set_text(s_camera_pending_lbl, ui_str(STR_LABEL_PENDING));
    lv_obj_set_style_text_font(s_camera_pending_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_style(s_camera_pending_lbl, &style_text_muted, 0);
    lv_obj_add_flag(s_camera_pending_lbl, LV_OBJ_FLAG_HIDDEN);  /* 초기값: 대기중인 CAM 없음 */
    s_camera_list = lv_list_create(camera_box);
    lv_obj_set_size(s_camera_list, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_add_flag(s_camera_list, LV_OBJ_FLAG_HIDDEN);
    s_camera_list_timer = lv_timer_create(refresh_camera_list_md, 1000, NULL);

    /* 상단 툴바 — 지금촬영/목록갱신 외에 나중에 다른 컨트롤도 여기 추가될 예정, 그래서
     * 목록/사진 판넬보다 위에 별도 행으로 둠. camera_box의 직접 자식(예전엔 s_camera_content라는
     * 빈 래퍼를 하나 더 씌웠는데 제거 — 이 툴바와 아래 split_row를 각자 HIDDEN 토글) */
    lv_obj_t *camera_toolbar = lv_obj_create(camera_box);
    lv_obj_set_size(camera_toolbar, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(camera_toolbar, LV_FLEX_FLOW_ROW);
    /* 드롭다운은 맨 왼쪽 고정, 나머지 버튼들은 한 덩어리로 맨 오른쪽에 붙임(2026-08-05,
     * 사용자 지시) — SPACE_BETWEEN을 camera_toolbar 직계 자식 2개(드롭다운, 버튼 묶음
     * camera_btn_group)에만 걸어서 그 사이만 벌어지게 함(자식이 4개면 전부 균등하게
     * 벌어져서 버튼들끼리도 떨어져 보였을 것) */
    lv_obj_set_flex_align(camera_toolbar, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(camera_toolbar, 0, 0);
    lv_obj_set_style_pad_all(camera_toolbar, 0, 0);
    lv_obj_add_flag(camera_toolbar, LV_OBJ_FLAG_HIDDEN);  /* 초기값: 연결 전이라 숨김 */
    s_camera_content = camera_toolbar;  /* HIDDEN 토글 대상 1/2 — split_row가 2/2 */

    /* CAM 선택 드롭다운(2026-08-05) — camera_toolbar 전체가 이미 미연결 시 숨겨지므로,
     * "CAM 1대뿐이어도 항상 표시"는 자동으로 충족됨(0대일 때만 안 보임, 그건 카메라 판넬
     * 자체가 "없음" 문구로 바뀌는 기존 동작과 동일선상이라 문제 없음 — 사용자 확인).
     * 옵션/매핑은 refresh_dashboard -> rebuild_camera_dropdown_if_changed가 채움.
     * 기본 폭(LV_DPI_DEF=130px)이 좁아 보인다는 지적 — 50px 더 키움 */
    s_camera_select_dd = lv_dropdown_create(camera_toolbar);
    lv_obj_set_width(s_camera_select_dd, LV_DPI_DEF + 50);
    lv_obj_set_style_pad_ver(s_camera_select_dd, 7, 0);  /* 2026-09-07 — 위아래 패딩 절반 */
    lv_obj_add_event_cb(s_camera_select_dd, cb_camera_select_changed, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *camera_btn_group = lv_obj_create(camera_toolbar);
    lv_obj_set_size(camera_btn_group, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(camera_btn_group, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(camera_btn_group, 0, 0);
    lv_obj_set_style_pad_all(camera_btn_group, 0, 0);

    lv_obj_t *btn_capture = lv_button_create(camera_btn_group);
    s_camera_capture_btn = btn_capture;
    lv_obj_add_event_cb(btn_capture, cb_capture_now, LV_EVENT_CLICKED, NULL);
    s_camera_capture_lbl = lv_label_create(btn_capture);
    lv_label_set_text(s_camera_capture_lbl, ui_str(STR_BTN_CAPTURE_NOW));
    lv_obj_set_style_text_font(s_camera_capture_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_camera_renew_btn = lv_button_create(camera_btn_group);
    lv_obj_add_event_cb(s_camera_renew_btn, cb_renew_list, LV_EVENT_CLICKED, NULL);
    s_camera_renew_lbl = lv_label_create(s_camera_renew_btn);
    lv_label_set_text(s_camera_renew_lbl, ui_str(STR_BTN_RENEW_LIST));
    lv_obj_set_style_text_font(s_camera_renew_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_delete_all = lv_button_create(camera_btn_group);
    lv_obj_add_event_cb(btn_delete_all, cb_delete_all, LV_EVENT_CLICKED, NULL);
    s_camera_delete_all_lbl = lv_label_create(btn_delete_all);
    lv_label_set_text(s_camera_delete_all_lbl, ui_str(STR_BTN_DELETE_ALL));
    lv_obj_set_style_text_font(s_camera_delete_all_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 목록(왼쪽)/사진(오른쪽) 판넬 — 툴바와 형제(camera_box 직접 자식), 좌우로 나열 */
    s_camera_split_row = lv_obj_create(camera_box);
    lv_obj_set_size(s_camera_split_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_camera_split_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(s_camera_split_row, 0, 0);
    lv_obj_set_style_pad_all(s_camera_split_row, 0, 0);
    lv_obj_add_flag(s_camera_split_row, LV_OBJ_FLAG_HIDDEN);  /* 초기값: 연결 전이라 숨김 */

    lv_obj_t *list_panel = lv_obj_create(s_camera_split_row);
    /* 45/55 -> 55/45로 재배분(2026-08-01, 사용자 지시: 목록 폭은 넓히고, 미리보기
     * 판넬은 실제 판넬 디코드 해상도(320x240)에 맞춰 줄임 — 아래 s_photo_box 참고).
     * 2026-08-05 — 고정 55%는 picture_panel이 320px 고정폭일 때만 우연히 맞는 값이라
     * 화면 크기/여백이 조금만 달라져도 어긋남(실기에서 320px 박스가 picture_panel 밖으로
     * 삐져나가 패닝해야 다 보이는 문제로 확인). flex_grow로 바꿔서 picture_panel이
     * 실제로 차지한 폭(아래 참고, 이제 내용물 크기로 결정됨)을 뺀 나머지를 자동으로
     * 채우게 함 — 퍼센트 계산에 안 의존 */
    lv_obj_set_size(list_panel, 0, LV_SIZE_CONTENT);  /* 폭 0=flex_grow가 결정(관례상 표기),
                                                          높이는 원래대로 내용물 크기 —
                                                          폭만 lv_obj_set_width로 바꾸면서
                                                          높이 지정이 빠져 패널이 작아졌던
                                                          실수 수정(2026-08-05) */
    lv_obj_set_flex_grow(list_panel, 1);
    lv_obj_set_flex_flow(list_panel, LV_FLEX_FLOW_COLUMN);
    /* 기본 테마 패딩(이 화면 DPI/해상도 조합에서 LVGL DISP_LARGE 버킷의 PAD_DEF=20px,
     * LV_DPX_CALC(130,24)로 확인)이 목록 컨트롤 폭을 그만큼 깎아먹고 있었음 — 절반(10px)로
     * 줄여서 목록 폭 확보(2026-08-05, 사용자 지시) */
    lv_obj_set_style_pad_all(list_panel, 10, 0);

    /* 제목 + 사진개수/SD사용량(오른쪽 정렬) — 2026-08-01, 사용자 지시 */
    lv_obj_t *list_title_row = lv_obj_create(list_panel);
    lv_obj_set_size(list_title_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(list_title_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(list_title_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(list_title_row, 0, 0);
    lv_obj_set_style_pad_all(list_title_row, 0, 0);

    s_list_title = lv_label_create(list_title_row);
    lv_label_set_text(s_list_title, ui_str(STR_PANEL_LIST));
    lv_obj_set_style_text_font(s_list_title, ui_font_get(UI_FONT_SIZE_18), 0);

    s_list_info_label = lv_label_create(list_title_row);
    lv_label_set_text(s_list_info_label, "");
    lv_obj_set_style_text_font(s_list_info_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(s_list_info_label, lv_palette_main(LV_PALETTE_GREY), 0);

    /* 2026-09-19(사진목록 UI 로컬화 — 페이지네이션 추가) — stats 탭의 nav_cluster와 동일
     * 패턴(±1/±10 버튼 + "현재/전체" 라벨), 목록 폭이 좁아서 제목줄과 합치지 않고 별도 행 */
    lv_obj_t *photo_nav_row = lv_obj_create(list_panel);
    lv_obj_set_size(photo_nav_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(photo_nav_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(photo_nav_row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(photo_nav_row, 0, 0);
    lv_obj_set_style_pad_all(photo_nav_row, 0, 0);
    lv_obj_set_style_pad_column(photo_nav_row, 4, 0);

    s_photo_jump_prev_btn = lv_button_create(photo_nav_row);
    style_inverted_control(s_photo_jump_prev_btn);
    lv_obj_set_style_text_color(s_photo_jump_prev_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_photo_jump_prev_btn, photo_jump_prev_page_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *photo_jump_prev_lbl = lv_label_create(s_photo_jump_prev_btn);
    lv_label_set_text(photo_jump_prev_lbl, ui_str(STR_BTN_JUMP_PREV10));
    lv_obj_set_style_text_font(photo_jump_prev_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_photo_prev_btn = lv_button_create(photo_nav_row);
    style_inverted_control(s_photo_prev_btn);
    lv_obj_set_style_text_color(s_photo_prev_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_photo_prev_btn, photo_prev_page_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *photo_prev_lbl = lv_label_create(s_photo_prev_btn);
    lv_label_set_text(photo_prev_lbl, ui_str(STR_BTN_PREV_PAGE));
    lv_obj_set_style_text_font(photo_prev_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_photo_page_label = lv_label_create(photo_nav_row);
    lv_obj_set_style_text_font(s_photo_page_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_photo_page_label, "");

    s_photo_next_btn = lv_button_create(photo_nav_row);
    style_inverted_control(s_photo_next_btn);
    lv_obj_set_style_text_color(s_photo_next_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_photo_next_btn, photo_next_page_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *photo_next_lbl = lv_label_create(s_photo_next_btn);
    lv_label_set_text(photo_next_lbl, ui_str(STR_BTN_NEXT_PAGE));
    lv_obj_set_style_text_font(photo_next_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_photo_jump_next_btn = lv_button_create(photo_nav_row);
    style_inverted_control(s_photo_jump_next_btn);
    lv_obj_set_style_text_color(s_photo_jump_next_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_photo_jump_next_btn, photo_jump_next_page_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *photo_jump_next_lbl = lv_label_create(s_photo_jump_next_btn);
    lv_label_set_text(photo_jump_next_lbl, ui_str(STR_BTN_JUMP_NEXT10));
    lv_obj_set_style_text_font(photo_jump_next_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_photo_list = lv_list_create(list_panel);
    lv_obj_set_size(s_photo_list, LV_PCT(100), 220);
    lv_obj_set_style_pad_all(s_photo_list, 0, 0);  /* 기본 테마 리스트 안쪽 여백 제거 — 박스 꽉 채움 */
    lv_obj_set_style_pad_row(s_photo_list, 2, 0);  /* 행 사이 최소 간격만 유지 */

    lv_obj_t *picture_panel = lv_obj_create(s_camera_split_row);
    /* 2026-08-05 — 퍼센트 폭(45%) 대신 내용물(s_photo_box, 320x240 고정) 크기에 맞춰
     * 자동으로 정해지도록 변경 — 위 list_panel 주석 참고. 이러면 사진 템플릿이 잘리거나
     * 패닝해야 보이는 일 자체가 구조적으로 없어짐(패널이 항상 템플릿 크기 이상이 됨) */
    lv_obj_set_size(picture_panel, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    /* 기본 테마 패딩 절반으로(list_panel과 동일 이유) — content-size라서 이 패딩만큼
     * picture_panel의 총 폭도 줄어들어, list_panel(flex_grow)이 그만큼 더 넓어짐
     * (2026-08-05, 사용자 지시) */
    lv_obj_set_style_pad_all(picture_panel, 10, 0);
    lv_obj_set_flex_flow(picture_panel, LV_FLEX_FLOW_COLUMN);
    /* cross_place는 기본값(START/좌측)을 그대로 둠 — "미리보기" 제목 라벨은 원래 좌정렬이었고
     * (사용자 지적, 2026-08-05), s_photo_box는 이제 패널 폭 자체가 320px에 맞춰지므로 정렬과
     * 무관하게 항상 꽉 참 */
    s_picture_title = lv_label_create(picture_panel);
    lv_label_set_text(s_picture_title, ui_str(STR_PANEL_PICTURE));
    lv_obj_set_style_text_font(s_picture_title, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 사진 없을 때 플레이스홀더 — 큼직한 박스만(아이콘은 뺌, 비트맵 폰트를 확대하니
     * 깨져 보였고 어차피 실제 사진이 오면 이 자리를 lv_image로 교체할 예정이라 불필요).
     * 전체화면 뷰어는 제거함(2026-08-01, PSRAM 예산에 안 맞아서 — 원본은 웹으로 봄).
     * 박스 크기를 판넬 디코드 해상도(320x240)에 고정 — 예전엔 100%폭+고정 220 높이라
     * 실제 사진(4:3)과 비율이 안 맞아 CONTAIN으로 줄어든 사진 주위에 여백이 크게 남고
     * "미리보기가 틀보다 작다"고 보였음(2026-08-01, 사용자 지적) */
    s_photo_box = lv_obj_create(picture_panel);
    lv_obj_set_size(s_photo_box, PHOTO_PANEL_DECODE_W, PHOTO_PANEL_DECODE_H);
    lv_obj_set_style_bg_color(s_photo_box, lv_palette_lighten(LV_PALETTE_GREY, 3), 0);
    /* 2026-08-05, 사용자 지시 — 라운드/기본 테마 패딩을 없애서 사진이 320x240에 여백 없이
     * 꽉 차게 함(그 전엔 이 안쪽 패딩 때문에 사진이 실제보다 작게, 여백을 두고 표시됐음).
     * 사진 없을 때 플레이스홀더 느낌을 위해 얇은 보더는 유지 */
    lv_obj_set_style_radius(s_photo_box, 0, 0);
    lv_obj_set_style_pad_all(s_photo_box, 0, 0);
    lv_obj_set_style_border_width(s_photo_box, 1, 0);
    lv_obj_set_style_border_color(s_photo_box, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_set_flex_flow(s_photo_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_photo_box, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_camera_photo_label = lv_label_create(s_photo_box);
    lv_label_set_text(s_camera_photo_label, ui_str(STR_PANEL_NO_PHOTO_YET));
    lv_obj_set_style_text_font(s_camera_photo_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_color(s_camera_photo_label, lv_palette_main(LV_PALETTE_GREY), 0);

    s_dashboard_timer = lv_timer_create(refresh_dashboard_md, 1000, NULL);

    /* 버튼 폭 통일(2026-08-09, 사용자 지시) — 지금까지 만든 메인 화면(상황판) 버튼들의 실측
     * 자연폭 중 최댓값을 기준폭으로 잡아 적용. 팝업 버튼(add_modal_button)은 s_action_btn_width가
     * 여기서 설정된 뒤부터 뜨므로 자동으로 같은 폭을 받음. 사진목록의 del_btn(휴지통 아이콘,
     * 반복되는 작은 버튼)은 성격이 달라 제외.
     * 2026-09-08(탭→진짜 탭전환) — 설정탭(재시작/각 Apply/시각설정) 버튼들은 이제 부팅
     * 시점에 존재하지 않아(그 탭이 선택돼야 생김) 이 배열에서 뺐음 — 그 버튼들은
     * build_option_tab() 안에서 이미 정해진 s_action_btn_width를 그대로 적용만 함(재계산 없음) */
    lv_obj_t *action_buttons[] = { btn_capture, s_camera_renew_btn, btn_delete_all };
    lv_obj_update_layout(lv_screen_active());
    for (size_t i = 0; i < sizeof(action_buttons) / sizeof(action_buttons[0]); i++) {
        lv_coord_t w = lv_obj_get_width(action_buttons[i]);
        if (w > s_action_btn_width) s_action_btn_width = w;
    }
    for (size_t i = 0; i < sizeof(action_buttons) / sizeof(action_buttons[0]); i++) {
        lv_obj_set_width(action_buttons[i], s_action_btn_width);
        lv_obj_center(lv_obj_get_child(action_buttons[i], 0));  /* 레이블 중앙정렬(2026-08-09) */
    }

    /* 2026-09-04(사용자 설계: "이벤트로 처리해") — 사진/목록/연결 완료 이벤트에 앱 쪽 반응을
     * 등록. 매틱 폴링하던 refresh_dashboard()의 해당 부분은 제거하고 여기로 옮김 */
    ui_post_init();  /* 2026-10-09 — 아래 콜백들은 다른 태스크에서 불려 ui_post로 LVGL에 넘김 */
    photo_rx_set_ready_cb(on_photo_result_event);
    node_hub_set_connect_event_cb(on_connect_result_event);
    node_hub_set_pair_rejected_cb(on_pair_rejected_event);
    stats_store_set_appended_cb(on_stats_appended);
    stats_store_set_restoring_cb(on_stats_restoring);   /* 2026-10-22 — 복원 중 잠금 화면 */
}

/* 2026-09-08(재설계) — 통계 팝업 닫기: 타이머 삭제 + 팝업 전체 삭제(lv_obj_delete — 이제
 * 실제 탭이 아니라 진짜 팝업이라 닫으면 완전히 없어짐) + 위젯 핸들 NULL */
static void cb_close_stats_popup(lv_event_t *e)
{
    (void)e;
    teardown_stats_tab();
}

static void teardown_stats_tab(void)
{
    size_t heap_before_close = MEMDIAG_HEAP();
    if (s_stats_page_timer) { lv_timer_delete(s_stats_page_timer); s_stats_page_timer = NULL; }
    lv_obj_delete(s_stats_popup);
    s_stats_popup = NULL;
    s_stats_popup_title = NULL;
    s_stats_tab_built = false;
    size_t heap_after_close = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG stats popup close: internal %u -> %u (freed %d bytes)",
             (unsigned)heap_before_close, (unsigned)heap_after_close,
             (int)heap_after_close - (int)heap_before_close);
    s_stats_overview_title = NULL;
    s_stats_scale_dd = NULL;
    s_overview_temp_badge = NULL;
    s_overview_temp_value = NULL;
    s_overview_humi_badge = NULL;
    s_overview_humi_value = NULL;
    s_overview_agar_value = NULL;
    s_overview_agar_pad = NULL;
    s_overview_co2_label = NULL;
    s_overview_nh3_label = NULL;
    s_stats_graph_view = NULL;
    s_stats_record_btn = NULL;
    /* 2026-09-15 — 표 관련 위젯(s_stats_delete_btn/table/nav 버튼들)은 이제 Record 팝업
     * 소속이라 teardown_record_tab()에서 NULL 처리됨 */
    /* 2026-09-11 — 스와이프 직후 팝업이 바로 닫히면 lv_async_call이 다음 루프에서 이미
     * 삭제된 위젯을 건드릴 수 있어 취소(use-after-free 방지) */
    lv_async_call_cancel(stats_graph_swipe_async_refresh, NULL);
    s_stats_gap_chart = NULL;
    s_stats_graph_swipe_hint = NULL;
    s_stats_chart_tap_label = NULL;
    s_stats_chart_tap_shown_series = -1;
    s_stats_graph_xaxis_row = NULL;
    for (int i = 0; i < STATS_GRAPH_X_LABEL_MAX; i++) s_stats_graph_x_labels[i] = NULL;
    s_stats_graph_max_row = NULL;
    s_stats_graph_min_row = NULL;
    for (int i = 0; i < STATS_GRAPH_SERIES_COUNT; i++) {
        s_stats_graph_max_label[i] = NULL;
        s_stats_graph_min_label[i] = NULL;
    }
    for (int i = 0; i < 3; i++) s_stats_cat_btn[i] = s_stats_seg[i] = NULL;
    for (int i = 0; i < 2; i++) s_stats_mode_btn[i] = NULL;
    for (int i = 0; i < 4; i++) s_stats_page_btn[i] = NULL;
    for (int i = 0; i < 6; i++) s_stats_leg_item[i] = s_stats_leg_sw[i] = s_stats_leg_lbl[i] = NULL;
    s_stats_graph_offset = 0;  /* 다음에 다시 열 땐 "지금" 창부터 */
}

/* 2026-09-11(사용자 지시 — "스크롤 바와 스크롤러블을 이 화면내에서 다 없애고 진행해") —
 * 개별 조상마다 하나씩 SCROLLABLE을 빼다가 chart_checkbox_row처럼 빠뜨리는 경우가 생김
 * (버튼 2개 추가로 그 줄이 넘쳐서 가로 스크롤바 발생, 사용자가 직접 목격). 통계 팝업 전체
 * 서브트리를 한 번에 순회하며 SCROLLABLE 플래그 + 스크롤바 자체를 다 꺼서 빠짐없이 처리 */
static void disable_scroll_recursive(lv_obj_t *obj)
{
    if (!obj) return;
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scrollbar_mode(obj, LV_SCROLLBAR_MODE_OFF);
    uint32_t cnt = lv_obj_get_child_count(obj);
    for (uint32_t i = 0; i < cnt; i++) {
        disable_scroll_recursive(lv_obj_get_child(obj, i));
    }
}

/* 2026-09-15(사용자 설계 — "상단바에서 기록(Record) 단추를 누르면 현재의 테이블이
 * 전화면 팝업으로... Delete all은 record popup에서") — 원본 레코드 표 전용 팝업. 통계
 * 팝업의 build_stats_tab()에 있던 표 관련 코드를 그대로 옮김(위젯 생성 내용 자체는
 * 불변, 부모/제목바만 바뀜) */
static void cb_close_record_popup(lv_event_t *e)
{
    (void)e;
    teardown_record_tab();
}

static void teardown_record_tab(void)
{
    size_t heap_before_close = MEMDIAG_HEAP();
    lv_obj_delete(s_record_popup);
    s_record_popup = NULL;
    s_record_popup_title = NULL;
    s_record_tab_built = false;
    size_t heap_after_close = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG record popup close: internal %u -> %u (freed %d bytes)",
             (unsigned)heap_before_close, (unsigned)heap_after_close,
             (int)heap_after_close - (int)heap_before_close);
    s_stats_delete_btn = NULL;
    s_stats_delete_lbl = NULL;
    s_stats_table_header_lbl = NULL;
    s_stats_jump_prev_btn = NULL;
    s_stats_jump_prev_lbl = NULL;
    s_stats_prev_btn = NULL;
    s_stats_prev_lbl = NULL;
    s_stats_page_label = NULL;
    s_stats_next_btn = NULL;
    s_stats_next_lbl = NULL;
    s_stats_jump_next_btn = NULL;
    s_stats_jump_next_lbl = NULL;
    s_stats_table = NULL;
}

static void cb_open_record_popup(lv_event_t *e)
{
    (void)e;
    build_record_tab();
}

static void build_record_tab(void)
{
    if (s_record_tab_built) return;
    s_record_tab_built = true;

    lv_obj_t *record_page = create_page_popup();
    s_record_popup = record_page;
    lv_obj_t *record_header = add_page_popup_header(record_page, ui_str(STR_TITLE_RECORD),
                                                      cb_close_record_popup, &s_record_popup_title);
    lv_obj_set_style_pad_hor(record_page, 4, 0);
    lv_obj_set_style_pad_bottom(record_page, 4, 0);
    lv_obj_set_style_pad_row(record_page, 4, 0);
    lv_obj_set_style_bg_color(record_page, lv_palette_lighten(LV_PALETTE_GREY, 2), 0);
    lv_obj_set_style_bg_opa(record_page, LV_OPA_COVER, 0);
    lv_obj_remove_flag(record_page, LV_OBJ_FLAG_SCROLLABLE);

    /* 2026-09-15(사용자 정정 — "닫기 왼쪽 우정렬") — 통계 팝업과 동일 이유(SPACE_BETWEEN
     * 3자식 균등분산 문제) */
    lv_obj_set_flex_grow(s_record_popup_title, 1);

    /* 2026-09-15(사용자 지시 — "제목바에 모두 삭제 단추를 옮기고 (단추 색은 빨강이
     * 좋겠어) 단추 높이는 제목바가 더 높아지지 않게") — 닫기(X) 바로 앞에 삽입 */
    /* 2026-09-15(사용자 지적 — "크기가 왜 작지? 주화면 Settings하고... X 닫기 버튼이랑
     * 높이가 같아야") — 패딩을 명시하면 오히려 기본(테마 디폴트) 버튼보다 작아짐(X 버튼/
     * Settings 버튼 둘 다 패딩 명시 없이 기본값 그대로 씀) — 명시적 패딩 전부 제거 */
    s_stats_delete_btn = lv_button_create(record_header);
    lv_obj_set_style_bg_color(s_stats_delete_btn, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_set_style_bg_opa(s_stats_delete_btn, LV_OPA_COVER, 0);
    lv_obj_add_event_cb(s_stats_delete_btn, cb_delete_stats_tap, LV_EVENT_CLICKED, NULL);
    lv_obj_move_to_index(s_stats_delete_btn, 1);
    s_stats_delete_lbl = lv_label_create(s_stats_delete_btn);
    lv_label_set_text(s_stats_delete_lbl, ui_str(STR_BTN_DELETE_STATS));
    lv_obj_set_style_text_color(s_stats_delete_lbl, lv_color_white(), 0);

    lv_obj_t *table_view = lv_obj_create(record_page);
    lv_obj_set_size(table_view, LV_PCT(100), 0);
    lv_obj_set_flex_grow(table_view, 1);
    lv_obj_set_flex_flow(table_view, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(table_view, 6, 0);
    lv_obj_set_style_border_width(table_view, 0, 0);

    /* 헤더(항목/값/시간) — 테이블 밖으로 분리해서 스크롤 안 되게 고정(사용자 지시:
     * "스크롤 안되야되. 이게 어려우면 테이블 밖에 둬도 되"), 우측 끝에 현재/전체 페이지도
     * 같이 표시(사용자 지시: "그 헤더 줄에 같이 넣으면") */
    lv_obj_t *stats_table_header_row = lv_obj_create(table_view);
    lv_obj_set_size(stats_table_header_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(stats_table_header_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(stats_table_header_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(stats_table_header_row, 0, 0);
    lv_obj_set_style_pad_all(stats_table_header_row, 4, 0);

    s_stats_table_header_lbl = lv_label_create(stats_table_header_row);
    lv_obj_set_style_text_font(s_stats_table_header_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text_fmt(s_stats_table_header_lbl, "%s / %s / %s", ui_str(STR_STATS_TABLE_HEADER_ITEM),
                           ui_str(STR_STATS_TABLE_HEADER_VALUE), ui_str(STR_STATS_TABLE_HEADER_TIME));

    /* 2026-09-07(사용자 지시 — "테이블 이동 단추 4개는 제목줄로 옮겨") — ±1/±10 버튼과
     * 페이지표시를 전부 한 묶음으로 헤더 우측에 배치 */
    lv_obj_t *stats_nav_cluster = lv_obj_create(stats_table_header_row);
    lv_obj_set_size(stats_nav_cluster, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(stats_nav_cluster, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(stats_nav_cluster, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(stats_nav_cluster, 0, 0);
    lv_obj_set_style_pad_column(stats_nav_cluster, 4, 0);
    lv_obj_set_style_border_width(stats_nav_cluster, 0, 0);

    s_stats_jump_prev_btn = lv_button_create(stats_nav_cluster);
    style_inverted_control(s_stats_jump_prev_btn);
    lv_obj_set_style_text_color(s_stats_jump_prev_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_stats_jump_prev_btn, stats_jump_prev_page_cb, LV_EVENT_CLICKED, NULL);
    s_stats_jump_prev_lbl = lv_label_create(s_stats_jump_prev_btn);
    lv_label_set_text(s_stats_jump_prev_lbl, ui_str(STR_BTN_JUMP_PREV10));
    lv_obj_set_style_text_font(s_stats_jump_prev_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_stats_prev_btn = lv_button_create(stats_nav_cluster);
    style_inverted_control(s_stats_prev_btn);
    lv_obj_set_style_text_color(s_stats_prev_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_stats_prev_btn, stats_prev_page_cb, LV_EVENT_CLICKED, NULL);
    s_stats_prev_lbl = lv_label_create(s_stats_prev_btn);
    lv_label_set_text(s_stats_prev_lbl, ui_str(STR_BTN_PREV_PAGE));
    lv_obj_set_style_text_font(s_stats_prev_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_stats_page_label = lv_label_create(stats_nav_cluster);
    lv_obj_set_style_text_font(s_stats_page_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_stats_page_label, "");

    s_stats_next_btn = lv_button_create(stats_nav_cluster);
    style_inverted_control(s_stats_next_btn);
    lv_obj_set_style_text_color(s_stats_next_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_stats_next_btn, stats_next_page_cb, LV_EVENT_CLICKED, NULL);
    s_stats_next_lbl = lv_label_create(s_stats_next_btn);
    lv_label_set_text(s_stats_next_lbl, ui_str(STR_BTN_NEXT_PAGE));
    lv_obj_set_style_text_font(s_stats_next_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_stats_jump_next_btn = lv_button_create(stats_nav_cluster);
    style_inverted_control(s_stats_jump_next_btn);
    lv_obj_set_style_text_color(s_stats_jump_next_btn, lv_palette_lighten(LV_PALETTE_GREY, 1), LV_STATE_DISABLED);
    lv_obj_add_event_cb(s_stats_jump_next_btn, stats_jump_next_page_cb, LV_EVENT_CLICKED, NULL);
    s_stats_jump_next_lbl = lv_label_create(s_stats_jump_next_btn);
    lv_label_set_text(s_stats_jump_next_lbl, ui_str(STR_BTN_JUMP_NEXT10));
    lv_obj_set_style_text_font(s_stats_jump_next_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_stats_table = lv_table_create(table_view);
    lv_obj_set_width(s_stats_table, LV_PCT(100));
    lv_obj_set_flex_grow(s_stats_table, 1);
    /* 2026-09-15(사용자 지시 — "현재 테이블을 2열로 보이고, 높이를 낮춘 후") — 항목/값/시간
     * 3칸짜리 열그룹을 좌우로 2벌(0-2, 3-5) — refresh_stats_table() 참고 */
    /* 2026-09-15(사용자 지시 — "시간 표시를 우측 끝으로 더 붙이면 아이템명에 더 폭을 줄 수
     * 있을 것 같고") — 시간(120)은 "12:34:56" 표시에 여유가 컸던 열이라 줄이고, 그만큼을
     * 아이템명(130->160)에 넘김. 합계(390)는 그대로라 col_divider 위치는 안 바뀜 */
    lv_table_set_column_count(s_stats_table, 6);
    lv_table_set_column_width(s_stats_table, 0, 160);
    lv_table_set_column_width(s_stats_table, 1, 140);
    lv_table_set_column_width(s_stats_table, 2, 90);
    lv_table_set_column_width(s_stats_table, 3, 160);
    lv_table_set_column_width(s_stats_table, 4, 140);
    lv_table_set_column_width(s_stats_table, 5, 90);
    lv_obj_set_style_text_font(s_stats_table, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_pad_ver(s_stats_table, 2, LV_PART_ITEMS);
    /* 2026-09-15(사용자 지시 — "아이템명 시작 위치도 좀 더 왼쪽에 붙이면(지금 여백의 반)") —
     * 테마 기본 pad_all(LV_PART_ITEMS)=24px(PAD_DEF, DISP_LARGE) 중 좌측만 절반(12)로 */
    lv_obj_set_style_pad_left(s_stats_table, 12, LV_PART_ITEMS);
    lv_obj_set_style_bg_opa(s_stats_table, LV_OPA_TRANSP, LV_PART_ITEMS | LV_STATE_PRESSED);
    /* 세로 스와이프로 페이지 이동(사용자 설계) — 좌측 스와이프=그래프전환은 표<->그래프
     * 전환 자체가 없어지면서 제거됨(cb_stats_table_gesture 참고) */
    lv_obj_add_event_cb(s_stats_table, cb_stats_table_gesture, LV_EVENT_GESTURE, NULL);

    /* 2026-09-15(사용자 질문 — "두 컬럼이라고 치고, 가운데 컬럼 구분자를 표시할 수 있나?") —
     * lv_table의 CUSTOM_1..4 셀 컨트롤 플래그는 이 LVGL 버전 draw 코드에서 실제로 안 읽힘
     * (lv_table.c 확인 — MERGE_RIGHT/TEXT_CROP만 소비됨, CUSTOM 플래그는 상태/스타일에
     * 연결 안 돼있어 원래 답("가능")이 틀렸음) — 대신 테이블 위에 얇은 세로선 오버레이로 구현.
     * x=160+140+90=390(왼쪽 열그룹 폭 합, 컬럼폭 상수와 반드시 같이 맞출 것) */
    lv_obj_t *col_divider = lv_obj_create(s_stats_table);
    lv_obj_remove_style_all(col_divider);
    lv_obj_add_flag(col_divider, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_set_size(col_divider, 2, LV_PCT(100));
    lv_obj_align(col_divider, LV_ALIGN_TOP_LEFT, 160 + 140 + 90, 0);
    lv_obj_set_style_bg_color(col_divider, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_set_style_bg_opa(col_divider, LV_OPA_COVER, 0);

    refresh_stats_table();
    disable_scroll_recursive(record_page);
}

/* 2026-10-28 — 점선 차트의 칸 값으로 칸 사이 선을 따라 점선을 직접 그림. 좌표는 lv_chart의
 * draw_series_line과 같은 식(x = 폭*i/(점수-1), y = 0~100을 아래→위로). 점선 무늬는 이어진 칸끼리 이어짐(끊기면 처음부터) */
static void cb_stats_gap_draw(lv_event_t *e)
{
    lv_obj_t *chart = lv_event_get_target(e);
    lv_layer_t *layer = lv_event_get_layer(e);
    lv_area_t ca;
    lv_obj_get_content_coords(chart, &ca);
    const int32_t w = lv_area_get_width(&ca), h = lv_area_get_height(&ca);
    const uint32_t cnt = lv_chart_get_point_count(chart);
    if (cnt < 2 || w <= 0 || h <= 0) return;

    lv_draw_line_dsc_t dsc;
    lv_draw_line_dsc_init(&dsc);
    dsc.base.layer = layer;
    dsc.width = lv_obj_get_style_line_width(s_stats_chart, LV_PART_ITEMS);   /* 실선과 같은 굵기 */
    dsc.opa = LV_OPA_COVER;
    const float period = STATS_GRAPH_DASH_ON_PX + STATS_GRAPH_DASH_OFF_PX;

    for (int s = 0; s < STATS_GRAPH_SERIES_COUNT; s++) {
        if (!s_stats_gap_series[s] || s_stats_gap_hidden[s]) continue;
        const int32_t *y = lv_chart_get_series_y_array(chart, s_stats_gap_series[s]);
        dsc.color = lv_chart_get_series_color(chart, s_stats_gap_series[s]);
        float phase = 0.0f;   /* 지금 무늬 위치(0~period) */
        for (uint32_t i = 0; i + 1 < cnt; i++) {
            if (y[i] == LV_CHART_POINT_NONE || y[i + 1] == LV_CHART_POINT_NONE) { phase = 0.0f; continue; }
            float x0 = ca.x1 + (float)((w * (int32_t)i) / (int32_t)(cnt - 1));
            float x1 = ca.x1 + (float)((w * (int32_t)(i + 1)) / (int32_t)(cnt - 1));
            float y0 = (float)lv_map(y[i], -s_stats_axis_margin, STATS_GRAPH_NORM_MAX + s_stats_axis_margin, ca.y1 + h, ca.y1);
            float y1 = (float)lv_map(y[i + 1], -s_stats_axis_margin, STATS_GRAPH_NORM_MAX + s_stats_axis_margin, ca.y1 + h, ca.y1);
            float len = sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            if (len <= 0.0f) continue;
            float t = 0.0f;
            /* 2026-10-28(LVGL 태스크 멈춤 — float 오차로 step이 0에 가까우면 t + step == t라 영원히 돎) — 매 회 반드시
             * 나아가게: 경계에 거의 닿았으면 무늬만 다음 상태로, 남은 길이가 거의 없으면 끝 */
            while (len - t >= 0.01f) {
                bool on = phase < STATS_GRAPH_DASH_ON_PX;
                float step = (on ? STATS_GRAPH_DASH_ON_PX : period) - phase;
                if (step < 0.01f) { phase = on ? STATS_GRAPH_DASH_ON_PX : 0.0f; continue; }
                float t_end = t + step < len ? t + step : len;
                if (on) {
                    dsc.p1.x = (int32_t)(x0 + (x1 - x0) * t / len + 0.5f);
                    dsc.p1.y = (int32_t)(y0 + (y1 - y0) * t / len + 0.5f);
                    dsc.p2.x = (int32_t)(x0 + (x1 - x0) * t_end / len + 0.5f);
                    dsc.p2.y = (int32_t)(y0 + (y1 - y0) * t_end / len + 0.5f);
                    lv_draw_line(layer, &dsc);
                }
                phase += t_end - t;
                if (phase >= period) phase -= period;
                t = t_end;
            }
        }
    }
}

/* 2026-09-08(재설계 — 상단바 통계 버튼이 여는 전체화면 팝업) */
static void build_stats_tab(void)
{
    if (s_stats_tab_built) return;  /* 이미 열려있음 */
    s_stats_tab_built = true;

    lv_obj_t *stats_page = create_page_popup();
    s_stats_popup = stats_page;
    lv_obj_t *stats_header = add_page_popup_header(stats_page, ui_str(STR_TAB_STATISTICS),
                                                     cb_close_stats_popup, &s_stats_popup_title);
    /* 2026-09-15(사용자 설계 — "통계 팝업 구조를 완전히 바꿔야겠는데... 상단바에서 기록
     * (Record) 단추를 누르면 현재의 테이블이 전화면 팝업으로... 1. 통계 제목바에 위치") —
     * 표는 별도 Record 팝업으로 분리(build_record_tab), 여기 제목바엔 여는 버튼만 */
    /* 2026-09-15(사용자 정정 — "닫기 버튼 좌측으로 우정렬") — 제목 라벨에 flex_grow를
     * 줘서 남는 공간을 제목이 다 먹게 하면, 뒤에 추가된 버튼들이 자연히 닫기 옆에 붙음
     * (SPACE_BETWEEN만으로는 3개 자식이 균등분산돼 가운데로 떠버렸음) */
    lv_obj_set_flex_grow(s_stats_popup_title, 1);
    /* 2026-09-15(사용자 지적 — "크기가 왜 작지?... X 닫기 버튼이랑 높이가 같아야") —
     * 패딩 명시 안 함(X/Settings 버튼과 동일하게 테마 기본값) */
    s_stats_record_btn = lv_button_create(stats_header);
    lv_obj_add_event_cb(s_stats_record_btn, cb_open_record_popup, LV_EVENT_CLICKED, NULL);
    lv_obj_move_to_index(s_stats_record_btn, 1);  /* [제목, 닫기] 사이 */
    lv_obj_t *stats_record_lbl = lv_label_create(s_stats_record_btn);
    lv_label_set_text(stats_record_lbl, ui_str(STR_BTN_RECORD));
    lv_obj_set_style_pad_hor(stats_page, 4, 0);
    lv_obj_set_style_pad_bottom(stats_page, 4, 0);
    lv_obj_set_style_pad_row(stats_page, 4, 0);
    lv_obj_set_style_bg_color(stats_page, lv_palette_lighten(LV_PALETTE_GREY, 2), 0);
    lv_obj_set_style_bg_opa(stats_page, LV_OPA_COVER, 0);

    /* 2026-09-07(임시 진단 — 사용자 지시: "통계탭에서 소모되는 메모리들을 측정해") — 어젯밤
     * 부팅단계별 프로파일링과 동일 기법, 이번엔 통계탭 위젯 생성 구간만 잘라서 측정 */
    size_t heap_before_stats_tab = MEMDIAG_HEAP();

    /* 2026-09-06(사용자 지시) — 일반로그/전력로그는 새 "로그" 탭(4번째)으로 이동함(아래
     * log_page 생성부 참고, 위젯/변수는 그대로 재사용). 이 탭은 이제 실제 시계열 통계 —
     * 그래프(Y=값, X=시간, 1h/12h/24h/1주일)는 다음 단계, 이번엔 최대/최소 판넬 +
     * 페이지네이션 값 테이블만 구현 */
    /* 개괄 판넬(2026-09-07 재설계, 구 "최대/최소 판넬") — 제목+Scale은 서브판넬 바깥
     * (전체폭), 그 아래 좌=온도/이산화탄소, 우=습도/암모니아 서브판넬(사용자 확정) */
    lv_obj_t *overview_box = lv_obj_create(stats_page);
    lv_obj_set_size(overview_box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(overview_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(overview_box, 6, 0);

    lv_obj_t *overview_header_row = lv_obj_create(overview_box);
    lv_obj_set_size(overview_header_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(overview_header_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(overview_header_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(overview_header_row, 0, 0);
    lv_obj_set_style_pad_all(overview_header_row, 0, 0);

    s_stats_overview_title = lv_label_create(overview_header_row);
    lv_label_set_text(s_stats_overview_title, ui_str(STR_PANEL_STATS_OVERVIEW));
    lv_obj_set_style_text_font(s_stats_overview_title, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-09-15(사용자 정정 — "아까 지시한게 섞였구만. 스케일 원래 위치로") — 그래프
     * 툴바로 옮겼던 걸 되돌림(Scale이 그래프뿐 아니라 Overview 계산에도 쓰여서, 그래프
     * 전용으로 옮기는 게 애초에 맞지 않았음) */
    lv_obj_t *overview_header_right = lv_obj_create(overview_header_row);
    lv_obj_set_size(overview_header_right, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(overview_header_right, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(overview_header_right, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(overview_header_right, 0, 0);
    lv_obj_set_style_pad_column(overview_header_right, 8, 0);
    lv_obj_set_style_border_width(overview_header_right, 0, 0);

    /* 2026-09-15(사용자 지시 — "스케일 드랍다운 왼쪽에 Period: label 추가") */
    lv_obj_t *scale_period_lbl = lv_label_create(overview_header_right);
    lv_label_set_text(scale_period_lbl, ui_str(STR_LABEL_PERIOD));
    lv_obj_set_style_text_font(scale_period_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_stats_scale_dd = lv_dropdown_create(overview_header_right);
    lv_dropdown_set_options(s_stats_scale_dd, ui_str(STR_STATS_SCALE_OPTIONS));
    lv_dropdown_set_selected(s_stats_scale_dd, 0);
    lv_obj_set_style_pad_ver(s_stats_scale_dd, 7, 0);
    lv_obj_set_style_text_font(s_stats_scale_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_stats_scale_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_stats_scale_dd, cb_stats_scale_changed, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *overview_sub_row = lv_obj_create(overview_box);
    lv_obj_set_size(overview_sub_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(overview_sub_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(overview_sub_row, 0, 0);
    lv_obj_set_style_pad_all(overview_sub_row, 0, 0);
    lv_obj_set_style_pad_column(overview_sub_row, 12, 0);

    lv_obj_t *overview_left_box = lv_obj_create(overview_sub_row);
    lv_obj_set_flex_grow(overview_left_box, 1);
    lv_obj_set_height(overview_left_box, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(overview_left_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(overview_left_box, 0, 0);
    lv_obj_set_style_pad_all(overview_left_box, 0, 0);

    /* 2026-09-15(사용자 설계 — "탭해서 토글"/"탭해서 서큘라", "역상으로(누를 수 있다는
     * 표시)... 콜론까지만") — 탭 가능한 3줄은 [badge(역상 pill, 콜론까지) + value(보통
     * 스타일)] 가로 배치. 탭 영역은 행 전체(badge+value 둘 다)로 넓게 잡음 */
    lv_obj_t *temp_row = lv_obj_create(overview_left_box);
    lv_obj_set_size(temp_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(temp_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(temp_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(temp_row, 0, 0);
    lv_obj_set_style_pad_all(temp_row, 0, 0);
    lv_obj_set_style_pad_column(temp_row, 4, 0);
    lv_obj_add_flag(temp_row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(temp_row, cb_overview_air_temp_tap, LV_EVENT_CLICKED, NULL);
    s_overview_temp_badge = lv_label_create(temp_row);
    lv_obj_set_style_text_font(s_overview_temp_badge, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_bg_color(s_overview_temp_badge, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_overview_temp_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(s_overview_temp_badge, lv_color_white(), 0);
    lv_obj_set_style_pad_all(s_overview_temp_badge, 4, 0);
    lv_obj_set_style_radius(s_overview_temp_badge, 4, 0);
    lv_label_set_text(s_overview_temp_badge, "");
    s_overview_temp_value = lv_label_create(temp_row);
    lv_obj_set_style_text_font(s_overview_temp_value, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_overview_temp_value, "");

    /* 2026-11-14(사용자 설계 — 개요 순서 Air T, Air H, Agar T, 그다음 CO2·암모니아) — Agar는 배지 평균만, 탭 없음(역상 아님). 오른쪽
     * 열에는 같은 높이의 빈칸(s_overview_agar_pad)을 둬서 CO2·암모니아 줄이 나란히 */
    s_overview_agar_value = lv_label_create(overview_left_box);
    lv_obj_set_style_text_font(s_overview_agar_value, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_overview_agar_value, "");

    s_overview_co2_label = lv_label_create(overview_left_box);
    lv_obj_set_style_text_font(s_overview_co2_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_overview_co2_label, "");

    lv_obj_t *overview_right_box = lv_obj_create(overview_sub_row);
    lv_obj_set_flex_grow(overview_right_box, 1);
    lv_obj_set_height(overview_right_box, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(overview_right_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(overview_right_box, 0, 0);
    lv_obj_set_style_pad_all(overview_right_box, 0, 0);

    lv_obj_t *humi_row = lv_obj_create(overview_right_box);
    lv_obj_set_size(humi_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(humi_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(humi_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(humi_row, 0, 0);
    lv_obj_set_style_pad_all(humi_row, 0, 0);
    lv_obj_set_style_pad_column(humi_row, 4, 0);
    lv_obj_add_flag(humi_row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(humi_row, cb_overview_air_humi_tap, LV_EVENT_CLICKED, NULL);
    s_overview_humi_badge = lv_label_create(humi_row);
    lv_obj_set_style_text_font(s_overview_humi_badge, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_bg_color(s_overview_humi_badge, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_overview_humi_badge, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(s_overview_humi_badge, lv_color_white(), 0);
    lv_obj_set_style_pad_all(s_overview_humi_badge, 4, 0);
    lv_obj_set_style_radius(s_overview_humi_badge, 4, 0);
    lv_label_set_text(s_overview_humi_badge, "");
    s_overview_humi_value = lv_label_create(humi_row);
    lv_obj_set_style_text_font(s_overview_humi_value, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_overview_humi_value, "");

    s_overview_agar_pad = lv_label_create(overview_right_box);
    lv_obj_set_style_text_font(s_overview_agar_pad, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_overview_agar_pad, " ");

    s_overview_nh3_label = lv_label_create(overview_right_box);
    lv_obj_set_style_text_font(s_overview_nh3_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_overview_nh3_label, "");

    /* 2026-09-15(사용자 설계 — "지금의 테이블과 그래프 오가는 걸 없애고... 모양은 현재로
     * 유지해도 되") — 페이저/스와이프 제거, 그래프가 통계 팝업에 직접 들어가 항상 보임.
     * 표는 build_record_tab()의 별도 팝업으로 분리됨 */
    lv_obj_remove_flag(stats_page, LV_OBJ_FLAG_SCROLLABLE);

    s_stats_graph_view = lv_obj_create(stats_page);
    lv_obj_set_size(s_stats_graph_view, LV_PCT(100), 0);
    lv_obj_set_flex_grow(s_stats_graph_view, 1);
    lv_obj_set_flex_flow(s_stats_graph_view, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_stats_graph_view, 0, 0);
    lv_obj_set_style_pad_all(s_stats_graph_view, 4, 0);
    lv_obj_set_style_pad_row(s_stats_graph_view, 4, 0);
    lv_obj_remove_flag(s_stats_graph_view, LV_OBJ_FLAG_SCROLLABLE);

    /* 2026-09-15(사용자 설계 — "Agar도 빨파흑노 중에... 최대 4개", "가스도 빨파 중에") —
     * 색은 그룹과 무관하게 슬롯 인덱스에 고정(0=빨강 1=파랑 2=검정 3=짙은노랑). 온습도는
     * 슬롯 0/1(빨/파)만 쓰고, Agar는 최대 4개(STATS_AGAR_MAX_SLOTS) 전부, 가스는 슬롯
     * 0/1(빨/파, STATS_GAS_MAX_SLOTS)만 써서 우연히 사용자가 원한 배색과 그대로 일치함 */
    /* 2026-11-14 — 실제 색은 갱신 때 보기·선 종류로(stats_graph_build_page). 여기는 처음 값일 뿐 */
    lv_color_t chart_colors_rt[STATS_GRAPH_SERIES_COUNT];
    for (int s = 0; s < STATS_GRAPH_SERIES_COUNT; s++) {
        chart_colors_rt[s] = lv_palette_main(LV_PALETTE_GREY);
        s_stats_applied_rgb[s] = 0xFFFFFFFFu;
    }

    /* 2026-09-15(사용자 설계 — "온습도/Agar/가스 이렇게 세가지로 나눠서 선택", "체크박스
     * 왼쪽에 드랍다운 같은게 필요할까?" -> 3버튼 세그먼트로 확정) — 그룹 선택은 체크박스
     * 줄의 맨 앞에 고정 3버튼. 선택된 그룹만 스타일로 구분(진하게) */
    lv_obj_t *chart_checkbox_row = lv_obj_create(s_stats_graph_view);
    lv_obj_set_size(chart_checkbox_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(chart_checkbox_row, LV_FLEX_FLOW_ROW);
    /* 2026-09-15(사용자 지적 — "체크박스의 세로 정렬이 가운데가 아니네") — cross-axis 정렬
     * 기본값(START=위쪽 정렬)이라 높이가 서로 다른 위젯들이 안 맞았음 */
    lv_obj_set_flex_align(chart_checkbox_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(chart_checkbox_row, 0, 0);
    lv_obj_set_style_pad_all(chart_checkbox_row, 0, 0);
    lv_obj_set_style_pad_column(chart_checkbox_row, 22, 0);   /* 2026-11-14(사용자 지시) — 단계 사이 */

    /* 2026-11-14(사용자 설계 — 그래프 보기 2단) — 1단: [T/H][Gas][Basic] [Kind][Device] [AirT][AirH][AgarT] 또는 보드 별명 ... [<<][>>].
     * 단추는 미리 다 만들고, 보일지·글씨·고름은 갱신 때마다 stats_graph_update_controls()가 정함.
     * 2026-09-15(사용자 지적 — "버튼이 높이가 높네 << >> 랑 같으면 좋겠어") — 글꼴은 기본값 그대로, 폭 좁게(pad 5/4) */
    lv_obj_t **btns[3] = { s_stats_cat_btn, s_stats_mode_btn, s_stats_page_btn };
    static const int s_btn_n[3] = { STATS_CAT_COUNT, STATS_TH_MODE_COUNT, STATS_PAGE_BTNS };
    static const lv_event_cb_t s_btn_cb[3] = { cb_stats_cat_tap, cb_stats_mode_tap, cb_stats_page_tap };
    /* 2026-11-14(사용자 결정) — 단계마다 한 덩어리(세그먼트): 같은 단계 단추는 1px 틈(경계선)으로 붙이고, 단계 사이는 줄 간격.
     * 단추는 네모(radius 0), 여백은 그대로 */
    for (int grp = 0; grp < 3; grp++) {
        lv_obj_t *seg = lv_obj_create(chart_checkbox_row);
        lv_obj_remove_style_all(seg);
        lv_obj_set_size(seg, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(seg, LV_FLEX_FLOW_ROW);
        lv_obj_set_style_pad_column(seg, 4, 0);   /* 2026-11-14(사용자 지시) — 단계 안 단추 사이 */
        lv_obj_remove_flag(seg, LV_OBJ_FLAG_SCROLLABLE);
        s_stats_seg[grp] = seg;
        for (int i = 0; i < s_btn_n[grp]; i++) {
            lv_obj_t *b = lv_button_create(seg);
            lv_obj_set_style_pad_hor(b, 5, 0);
            lv_obj_set_style_pad_ver(b, 4, 0);
            lv_obj_set_style_radius(b, 0, 0);
            lv_obj_set_style_min_width(b, 44, 0);   /* 2026-11-14(사용자 결정) — T·H처럼 짧은 글씨도 누르기 쉽게, 긴 글씨는 그만큼 넓게 */
            lv_obj_set_style_shadow_width(b, 0, 0);
            lv_obj_add_event_cb(b, s_btn_cb[grp], LV_EVENT_CLICKED, (void *)(intptr_t)i);
            lv_obj_t *l = lv_label_create(b);
            lv_label_set_text(l, "");
            lv_obj_center(l);
            lv_obj_add_flag(b, LV_OBJ_FLAG_HIDDEN);
            btns[grp][i] = b;
        }
    }

    /* 2026-09-11(사용자 지시 — "스와이프, 더블탭 다 없애고 그냥 버튼으로 해야겠다") — "우측 끝 정렬"(사용자 지시): 스페이서로 << >>를
     * 줄 오른쪽 끝으로 */
    lv_obj_t *pan_btn_spacer = lv_obj_create(chart_checkbox_row);
    lv_obj_remove_style_all(pan_btn_spacer);
    lv_obj_set_size(pan_btn_spacer, 1, 1);
    lv_obj_set_flex_grow(pan_btn_spacer, 1);

    /* 2026-09-15(사용자 지시 — "<< >> 버튼 크기, 색상도 테이블 이동처럼") — 통계 표
     * prev/next 버튼과 동일한 style_inverted_control() 재사용 */
    lv_obj_t *pan_left_btn = lv_button_create(chart_checkbox_row);
    style_inverted_control(pan_left_btn);
    lv_obj_t *pan_left_lbl = lv_label_create(pan_left_btn);
    lv_label_set_text(pan_left_lbl, "<<");
    lv_obj_add_event_cb(pan_left_btn, cb_stats_graph_pan_left_tap, LV_EVENT_CLICKED, NULL);

    lv_obj_t *pan_right_btn = lv_button_create(chart_checkbox_row);
    style_inverted_control(pan_right_btn);
    lv_obj_t *pan_right_lbl = lv_label_create(pan_right_btn);
    lv_label_set_text(pan_right_lbl, ">>");
    lv_obj_add_event_cb(pan_right_btn, cb_stats_graph_pan_right_tap, LV_EVENT_CLICKED, NULL);

    /* 2026-11-14(사용자 결정 — 체크박스 대신 legend) — 2단: 선마다 "■ 이름", 누르지 않음 */
    lv_obj_t *legend_row = lv_obj_create(s_stats_graph_view);
    lv_obj_remove_style_all(legend_row);
    lv_obj_set_size(legend_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(legend_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(legend_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_column(legend_row, 14, 0);
    lv_obj_set_style_pad_left(legend_row, 4, 0);
    lv_obj_remove_flag(legend_row, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(legend_row, LV_OBJ_FLAG_SCROLLABLE);
    for (int s = 0; s < STATS_GRAPH_SERIES_COUNT; s++) {
        lv_obj_t *it = lv_obj_create(legend_row);
        lv_obj_remove_style_all(it);
        lv_obj_set_size(it, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(it, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(it, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_pad_column(it, 5, 0);
        lv_obj_remove_flag(it, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(it, LV_OBJ_FLAG_HIDDEN);
        lv_obj_t *sw = lv_obj_create(it);
        lv_obj_remove_style_all(sw);
        lv_obj_set_size(sw, 12, 12);
        lv_obj_set_style_radius(sw, 2, 0);
        lv_obj_set_style_bg_opa(sw, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(sw, chart_colors_rt[s], 0);
        lv_obj_t *lb = lv_label_create(it);
        lv_obj_set_style_text_font(lb, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_label_set_text(lb, "");
        s_stats_leg_item[s] = it;
        s_stats_leg_sw[s] = sw;
        s_stats_leg_lbl[s] = lb;
    }

    s_stats_chart = lv_chart_create(s_stats_graph_view);
    lv_obj_set_size(s_stats_chart, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_grow(s_stats_chart, 1);
    lv_chart_set_type(s_stats_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(s_stats_chart, STATS_GRAPH_POINT_COUNT);
    lv_chart_set_axis_range(s_stats_chart, LV_CHART_AXIS_PRIMARY_Y, 0, STATS_GRAPH_NORM_MAX);   /* 여유는 refresh_stats_graph에서 */
    lv_chart_set_div_line_count(s_stats_chart, 3, 0);
    lv_obj_add_event_cb(s_stats_chart, cb_stats_chart_tap, LV_EVENT_CLICKED, NULL);
    for (int s = 0; s < STATS_GRAPH_SERIES_COUNT; s++) {
        s_stats_chart_series[s] = lv_chart_add_series(s_stats_chart, chart_colors_rt[s], LV_CHART_AXIS_PRIMARY_Y);
    }
    /* 2026-09-11(사용자 지적 — "상단에 4계열 최대값, 하단에 4계열 최소값") — 정규화상
     * 100=그 계열의 실제 최대, 0=실제 최소라서 차트 맨 위/맨 아래와 항상 일치. 표시여부/
     * 값은 매 갱신마다 refresh_stats_graph()가 정함 */
    s_stats_graph_max_row = lv_obj_create(s_stats_chart);
    lv_obj_remove_style_all(s_stats_graph_max_row);
    lv_obj_add_flag(s_stats_graph_max_row, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_set_size(s_stats_graph_max_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_stats_graph_max_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(s_stats_graph_max_row, 6, 0);
    lv_obj_align(s_stats_graph_max_row, LV_ALIGN_TOP_MID, 0, 0);

    s_stats_graph_min_row = lv_obj_create(s_stats_chart);
    lv_obj_remove_style_all(s_stats_graph_min_row);
    lv_obj_add_flag(s_stats_graph_min_row, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_set_size(s_stats_graph_min_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_stats_graph_min_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(s_stats_graph_min_row, 6, 0);
    lv_obj_align(s_stats_graph_min_row, LV_ALIGN_BOTTOM_MID, 0, 0);

    /* 2026-09-12(사용자 지시 — "최대/최소값을 현재 탭하면 값 보여주는 것처럼 하얀 박스 위에
     * 글씨를 써") — 방금 지운 탭-값 박스와 동일한 스타일(흰 배경 80% 불투명, 패딩4, radius4),
     * 글자색만 그 계열 색 그대로 유지 */
    for (int s = 0; s < STATS_GRAPH_SERIES_COUNT; s++) {
        s_stats_graph_max_label[s] = lv_label_create(s_stats_graph_max_row);
        lv_obj_add_flag(s_stats_graph_max_label[s], LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_text_font(s_stats_graph_max_label[s], ui_font_get(UI_FONT_SIZE_12), 0);
        lv_obj_set_style_text_color(s_stats_graph_max_label[s], chart_colors_rt[s], 0);
        lv_obj_set_style_bg_color(s_stats_graph_max_label[s], lv_color_white(), 0);
        /* 2026-09-15(사용자 지적 — "여기 선이 있으면 글씨가 덮혀서 잘 안보여") — 이제 추세선이
         * 창 전체에 거의 항상 이어져 그려져서, 80% 불투명(LV_OPA_80)이던 배경 뒤로 선이 비치는
         * 일이 잦아짐 — 완전 불투명으로 변경 */
        lv_obj_set_style_bg_opa(s_stats_graph_max_label[s], LV_OPA_COVER, 0);
        lv_obj_set_style_pad_all(s_stats_graph_max_label[s], 4, 0);
        lv_obj_set_style_radius(s_stats_graph_max_label[s], 4, 0);
        /* 2026-09-12(사용자 지시 — "암모니아는 잘 안보일 수 있잖아. 글씨에 까만 테두리
         * 둘 수 있어?") — LVGL 9 텍스트 외곽선 스타일, 모든 계열에 공통 적용 */
        lv_obj_set_style_text_outline_stroke_color(s_stats_graph_max_label[s], lv_color_black(), 0);
        lv_obj_set_style_text_outline_stroke_width(s_stats_graph_max_label[s], 1, 0);
        lv_obj_set_style_text_outline_stroke_opa(s_stats_graph_max_label[s], LV_OPA_COVER, 0);
        lv_label_set_text(s_stats_graph_max_label[s], "");

        s_stats_graph_min_label[s] = lv_label_create(s_stats_graph_min_row);
        lv_obj_add_flag(s_stats_graph_min_label[s], LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_text_font(s_stats_graph_min_label[s], ui_font_get(UI_FONT_SIZE_12), 0);
        lv_obj_set_style_text_color(s_stats_graph_min_label[s], chart_colors_rt[s], 0);
        lv_obj_set_style_bg_color(s_stats_graph_min_label[s], lv_color_white(), 0);
        lv_obj_set_style_bg_opa(s_stats_graph_min_label[s], LV_OPA_COVER, 0);
        lv_obj_set_style_pad_all(s_stats_graph_min_label[s], 4, 0);
        lv_obj_set_style_radius(s_stats_graph_min_label[s], 4, 0);
        lv_obj_set_style_text_outline_stroke_color(s_stats_graph_min_label[s], lv_color_black(), 0);
        lv_obj_set_style_text_outline_stroke_width(s_stats_graph_min_label[s], 1, 0);
        lv_obj_set_style_text_outline_stroke_opa(s_stats_graph_min_label[s], LV_OPA_COVER, 0);
        lv_label_set_text(s_stats_graph_min_label[s], "");
    }
    /* 2026-09-11(그래프 재설계 — "라인+도트인데 라인만 그리는 걸로") — 점마커(LV_PART_INDICATOR)
     * 크기를 0으로 — 선만 남음 */
    lv_obj_set_style_width(s_stats_chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(s_stats_chart, 0, LV_PART_INDICATOR);

    /* 2026-09-11(그래프 재설계 — "값이 없는 슬롯마다 그 자리에 점만") — 실데이터 차트와
     * 정확히 같은 위치/크기로 겹쳐그리는 두 번째 차트. LVGL은 자식을 부모 위에 그리므로
     * s_stats_chart의 자식으로 만들면 따로 정렬 계산 없이 자동으로 겹침. 선은 숨기고
     * (LV_PART_ITEMS 폭 0) 점마커만 보이게 — 위 실데이터 차트와 반대 스타일 */
    s_stats_gap_chart = lv_chart_create(s_stats_chart);
    lv_obj_set_size(s_stats_gap_chart, LV_PCT(100), LV_PCT(100));
    lv_obj_add_flag(s_stats_gap_chart, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_set_pos(s_stats_gap_chart, 0, 0);
    lv_obj_remove_flag(s_stats_gap_chart, LV_OBJ_FLAG_CLICKABLE);  /* 탭이 밑 실데이터 차트로 전달되게 */
    lv_obj_set_style_bg_opa(s_stats_gap_chart, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_stats_gap_chart, 0, 0);
    /* 2026-10-28(사용자 지적 — 1시간 그래프가 이어지지 않고 겹쳐 보임) — 테마 여백(pad_small, 약 10px)이 남아 점선이 실선보다
     * 사방으로 안쪽에 그려져 경계에서 어긋났음. 부모(실선 차트)의 안쪽 영역을 그대로 채우므로 여백 0이어야 좌표가 같음 */
    lv_obj_set_style_pad_all(s_stats_gap_chart, 0, 0);
    lv_chart_set_type(s_stats_gap_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(s_stats_gap_chart, STATS_GRAPH_POINT_COUNT);
    lv_chart_set_axis_range(s_stats_gap_chart, LV_CHART_AXIS_PRIMARY_Y, 0, STATS_GRAPH_NORM_MAX);
    lv_chart_set_div_line_count(s_stats_gap_chart, 0, 0);
    /* 2026-09-15(사용자 지적 — "내가 의도한 건 점을 찍는 게 아니고, 선의 스타일이 점으로
     * 바뀌는 건데") — 점마커 오버레이 대신 점선 스타일의 선으로 변경. LVGL 차트는 LV_PART_
     * ITEMS에 line_dash_width/line_dash_gap을 읽어서 그대로 점선 렌더링함(lv_chart.c 확인).
     * 실데이터 차트(s_stats_chart)와 저신뢰 구간이 겹쳐 그려지던 버그(실선+점 동시 표시)도
     * refresh_stats_graph()에서 두 시리즈가 같은 슬롯에 동시에 값을 안 갖도록 상호배타적으로
     * 고침 — 경계 슬롯 하나씩만 겹쳐서 실선<->점선이 끊김 없이 이어지게 함 */
    lv_obj_set_style_line_width(s_stats_gap_chart, lv_obj_get_style_line_width(s_stats_chart, LV_PART_ITEMS), LV_PART_ITEMS);   /* 실선과 같은 굵기 */
    /* 2026-10-28 — 점선 스타일(dash 6/5)은 뺌: 기운 선엔 안 먹어서 직접 그리기로 점선을 만듦 */
    lv_obj_set_style_line_opa(s_stats_gap_chart, LV_OPA_TRANSP, LV_PART_ITEMS);   /* 차트 자체 선은 숨기고 */
    lv_obj_add_event_cb(s_stats_gap_chart, cb_stats_gap_draw, LV_EVENT_DRAW_MAIN_END, NULL);
    lv_obj_set_style_width(s_stats_gap_chart, 0, LV_PART_INDICATOR);
    lv_obj_set_style_height(s_stats_gap_chart, 0, LV_PART_INDICATOR);
    for (int s = 0; s < STATS_GRAPH_SERIES_COUNT; s++) {
        s_stats_gap_series[s] = lv_chart_add_series(s_stats_gap_chart, chart_colors_rt[s], LV_CHART_AXIS_PRIMARY_Y);
        s_stats_gap_hidden[s] = false;
    }

    /* 2026-09-12(사용자 지시 — 좌상단 고정 박스는 지우고 탭 위치에 다시 만듦, "연한 노란색은
     * 눌러서 나온 경험을 제공하려는 거야" — 즉 상시 표시되는 min/max 범례(흰색)와 의도적으로
     * 다른 색으로 구분. "암모니아는 잘 안보일 수 있잖아" → 검정 글자 외곽선 추가) — 위치는
     * 매 탭마다 cb_stats_chart_tap()이 실제 탭 지점으로 재배치, CLICKABLE을 꺼서 다음 탭이
     * 이 박스가 아니라 밑 차트로 그대로 전달되게 함(원 설계: "must NOT intercept taps") */
    s_stats_chart_tap_label = lv_label_create(s_stats_chart);
    lv_obj_add_flag(s_stats_chart_tap_label, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_add_flag(s_stats_chart_tap_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(s_stats_chart_tap_label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_text_font(s_stats_chart_tap_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_bg_color(s_stats_chart_tap_label, lv_palette_lighten(LV_PALETTE_YELLOW, 4), 0);
    lv_obj_set_style_bg_opa(s_stats_chart_tap_label, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_stats_chart_tap_label, 4, 0);
    lv_obj_set_style_radius(s_stats_chart_tap_label, 4, 0);
    lv_obj_set_style_text_outline_stroke_color(s_stats_chart_tap_label, lv_color_black(), 0);
    lv_obj_set_style_text_outline_stroke_width(s_stats_chart_tap_label, 1, 0);
    lv_obj_set_style_text_outline_stroke_opa(s_stats_chart_tap_label, LV_OPA_COVER, 0);
    lv_label_set_text(s_stats_chart_tap_label, "");

    /* 2026-09-11(사용자 지시 — "스와이프, 더블탭 다 없애고 그냥 버튼으로") — 버튼 클릭 시에도
     * 잠깐 보였다가 실제 갱신 끝나면 숨겨짐(stats_graph_pan/stats_graph_swipe_async_refresh) */
    s_stats_graph_swipe_hint = lv_label_create(s_stats_chart);
    lv_obj_add_flag(s_stats_graph_swipe_hint, LV_OBJ_FLAG_IGNORE_LAYOUT);
    lv_obj_add_flag(s_stats_graph_swipe_hint, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_style_text_font(s_stats_graph_swipe_hint, ui_font_get(UI_FONT_SIZE_30), 0);
    lv_obj_set_style_bg_color(s_stats_graph_swipe_hint, lv_color_white(), 0);
    lv_obj_set_style_bg_opa(s_stats_graph_swipe_hint, LV_OPA_80, 0);
    lv_obj_set_style_pad_all(s_stats_graph_swipe_hint, 8, 0);
    lv_obj_set_style_radius(s_stats_graph_swipe_hint, 6, 0);
    lv_obj_align(s_stats_graph_swipe_hint, LV_ALIGN_CENTER, 0, 0);
    lv_label_set_text(s_stats_graph_swipe_hint, "");

    /* 2026-09-11(그래프 재설계 항목5) — 상대 X축 라벨 줄(차트 바로 아래, 고정 높이).
     * 최대 개수만큼 미리 만들어두고 매 갱신 때 그 스케일에 필요한 개수만 보이게 함 */
    s_stats_graph_xaxis_row = lv_obj_create(s_stats_graph_view);
    lv_obj_set_size(s_stats_graph_xaxis_row, LV_PCT(100), 18);
    lv_obj_set_style_border_width(s_stats_graph_xaxis_row, 0, 0);
    lv_obj_set_style_pad_all(s_stats_graph_xaxis_row, 0, 0);
    for (int i = 0; i < STATS_GRAPH_X_LABEL_MAX; i++) {
        s_stats_graph_x_labels[i] = lv_label_create(s_stats_graph_xaxis_row);
        lv_obj_add_flag(s_stats_graph_x_labels[i], LV_OBJ_FLAG_IGNORE_LAYOUT);
        lv_obj_set_style_text_font(s_stats_graph_x_labels[i], ui_font_get(UI_FONT_SIZE_12), 0);
        lv_label_set_text(s_stats_graph_x_labels[i], "");
    }

    /* 2026-09-15(사용자 설계) — ">>"(표로 전환) 버튼 삭제, Record 버튼(제목바)이 그 역할 대체 */

    s_stats_page_timer = lv_timer_create(refresh_stats_page_md, 60000, NULL);  /* 주기는 refresh_stats_page()가 분 경계로 맞춤 */
    /* 2026-09-15(사용자 지적 — "그래프가, 띄우자마자는 안 나오는 버그") — lv_timer_create()는
     * 주기의 첫 실행을 바로 하지 않고 2000ms 뒤로 미루므로, 팝업을 열자마자는 직전 상태(보통
     * 빈 차트)가 그대로 보임. 타이머와 별개로 지금 한 번 직접 그림 */
    s_stats_graph_force_refresh = true;
    refresh_stats_page(NULL);
    /* 2026-09-15 — "그리기 완료" 실측용, 한 번만 등록(디스플레이 전체 리프레시 이벤트라
     * 차트 객체가 아니라 디스플레이에 건다) */
    lv_display_add_event_cb(lv_display_get_default(), cb_stats_draw_refr_ready, LV_EVENT_REFR_READY, NULL);

    /* 이 시점까지 만들어진 통계 팝업 전체(테이블뷰+그래프뷰 포함)를 순회하며 스크롤 완전 차단.
     * 테이블 행(refresh_stats_table)은 Record 팝업에서 새 기록이 오면 다시 채워지지만 그쪽은 생성 시점에
     * 개별적으로 이미 SCROLLABLE을 빼고 있음(기존 코드) */
    disable_scroll_recursive(stats_page);

    size_t heap_after_stats_tab = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG stats tab widget cost: internal %u -> %u (used %d bytes)",
             (unsigned)heap_before_stats_tab, (unsigned)heap_after_stats_tab,
             (int)heap_before_stats_tab - (int)heap_after_stats_tab);
}

static void cb_stats_btn_tap(lv_event_t *e)
{
    (void)e;
    /* 2026-09-11(사용자 지시 — "조치를 취하지 않고... 통계 팝업을 열려고 시도할 때, SD
     * 불량이라 통계 팝업을 열 수 없다고 알려야되") — SD I/O 에러 활성 중엔 팝업 자체를
     * 안 열고 안내만 표시 */
    if (s_sd_io_fail_active) {
        show_alert_popup(ui_str(STR_MSG_STATS_BLOCKED_SD_FAIL), MODAL_KIND_WARNING);
        return;
    }
    /* 2026-10-23(사용자 설계) — 열 때마다 공기 온습도는 정밀(기본)로 */
    s_overview_air_temp_precise = s_overview_air_humi_precise = true;
    build_stats_tab();
}

/* 2026-09-08(카메라 팝업 추출), 2026-09-22(사용자 지시 — "캠 연결 없어도 센스처럼 팝업이
 * 열려야되") — 카메라판넬 제목 탭. 연결된 CAM 0대여도 센서 판넬(cb_stats_btn_tap)과 동일하게
 * 항상 팝업을 엶 — 예전엔 0대일 때 회색으로 탭 불가 처리했었는데 그 설계를 뒤집음 */
static void cb_camera_btn_tap(lv_event_t *e)
{
    (void)e;
    build_camera_tab();
}

static void cb_close_camera_popup(lv_event_t *e)
{
    (void)e;
    teardown_camera_tab();
}

/* 2026-09-08(카메라 팝업 추출) — 통계/설정과 달리 콘텐츠를 새로 안 짓고 기존
 * toolbar(s_camera_content)/split_row(s_camera_split_row)를 이 팝업으로 재부모화만 함.
 * 그 안의 드롭다운/목록/미리보기에 걸린 기존 이벤트 콜백·비동기 이벤트(on_photo_result_event
 * 등)는 위젯이 죽지 않으므로 손댈 필요가 없음 — refresh_dashboard()가 이미 매 틱 그
 * 내용을 최신으로 유지해줌(부모가 어디든 무관) */
static void build_camera_tab(void)
{
    if (s_camera_popup) return;  /* 이미 열려있음 */

    /* 2026-09-22(사용자 지시 — "팝업 열 때마다 말하지 않아도 측정해야되") — 팝업 열기
     * 시작 시점의 internal free. 실제 known-camera 스캔/드롭다운/사진목록 채움은 이
     * 함수가 아니라 다음 refresh_dashboard() 틱에서 일어나므로(아래 known_cam_macs 관련
     * 주석 참고), 여기서는 시작점만 찍고 실제 변화는 refresh_dashboard() 쪽 로그로 추적 */
    size_t heap_before_open = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG camera popup open: internal=%u (start)", (unsigned)heap_before_open);

    lv_obj_t *popup = create_page_popup();
    s_camera_popup = popup;
    add_page_popup_header(popup, ui_str(STR_GROUP_CAMERA), cb_close_camera_popup, &s_camera_popup_title);
    lv_obj_set_style_pad_hor(popup, 4, 0);

    lv_obj_set_parent(s_camera_content, popup);
    lv_obj_set_parent(s_camera_split_row, popup);
    /* 2026-09-22(사용자 지시로 0대 연결에서도 팝업이 열리게 되면서 수정) — 더 이상 "항상
     * 연결됨"을 가정할 수 없음. s_camera_selectable_prev(라이브 연결 or SD 이력 카메라 중
     * 하나라도 있으면 true, refresh_dashboard()가 매 틱 갱신)로 지금 실제 상태를 즉시 판단
     * (다음 틱까지 기다리지 않음) — 아무것도 없으면 toolbar/split_row는 계속 숨겨두고,
     * 다음 refresh_dashboard() 틱이 카메라(라이브든 SD 이력이든)를 감지하면 그때 자연히
     * 보여줌(기존 로직, 위 camera_selectable 분기 참고) */
    /* 2026-09-22(사용자 지적 — "연결된 적 없는 보드는 아무 것도 안 나오네") — s_camera_empty는 메인화면 camera_box
     * 소속이라 팝업 안에서는 안 보여서 팝업 전용 안내 라벨을 둠.
     * 2026-09-28(사용자 지시) — 예전엔 여기서 바로 "연결된 카메라 없음"을 띄웠는데, SD 이력 카메라는 다음 갱신
     * 틱에서야 훑으므로 이력이 있어도 잠깐 "없음"이 보였다가 바뀌었음. 이제 "불러오는 중"으로 시작하고, 결과는
     * refresh_dashboard()가 정함 */
    s_camera_popup_msg = lv_label_create(popup);
    lv_label_set_text(s_camera_popup_msg, ui_str(STR_CAMERA_POPUP_LOADING));
    lv_obj_set_style_text_font(s_camera_popup_msg, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_center(s_camera_popup_msg);
    if (s_camera_selectable_prev) {
        lv_obj_remove_flag(s_camera_content, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_camera_split_row, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_camera_popup_msg, LV_OBJ_FLAG_HIDDEN);
    }

    /* 목록 행은 이제 팝업이 열려 있을 때만 만듦(refresh_photo_list_ui 주석) — 열자마자 첫 페이지를 채우고
     * 맨 위(최신) 사진을 선택 */
    s_photo_page_index = 0;
    refresh_photo_list_ui(0);
}

static void teardown_camera_tab(void)
{
    if (!s_camera_popup) return;
    size_t heap_before_close = MEMDIAG_HEAP();

    lv_obj_set_parent(s_camera_content, s_camera_box);
    lv_obj_set_parent(s_camera_split_row, s_camera_box);
    /* 주화면으로 돌아온 toolbar/split_row는 무조건 숨김(주화면은 s_camera_dash_list만
     * 보여줌) — 다음 틱의 camera_connected 재계산을 기다리면 그 사이 한 틱 동안 주화면에
     * 툴바가 보이는 깜빡임이 생길 수 있어 여기서 바로 정리 */
    lv_obj_add_flag(s_camera_content, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_camera_split_row, LV_OBJ_FLAG_HIDDEN);

    lv_obj_delete(s_camera_popup);
    s_camera_popup = NULL;
    s_camera_popup_title = NULL;
    s_camera_popup_msg = NULL;  /* 팝업의 자식이라 위에서 같이 지워짐 */
    refresh_photo_list_ui(-1);  /* 팝업이 닫혔으니 목록 행을 지움(선택 상태는 유지) */

    size_t heap_after_close = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG camera popup close: internal %u -> %u (freed %d bytes)",
             (unsigned)heap_before_close, (unsigned)heap_after_close,
             (int)heap_after_close - (int)heap_before_close);
}

/* ════════════════════════════════════════════════════════════
 * 개별설정 팝업(2026-09-08, 사용자 설계 — 연결 기능 주화면 이관) — 연결된 장치 행 탭.
 * Alias 편집 + [센서만]측정주기 편집 + 연결끊기. 측정주기 위젯/로직(select_sensor,
 * s_sens_measure_dd, cb_sens_measure_interval_changed 등)은 예전 설정탭 것을 그대로 재사용 —
 * 여기로 옮겨 지어질 뿐 아무 로직도 안 바뀜.
 * ════════════════════════════════════════════════════════════ */
static void cb_device_keyboard_hide(lv_event_t *e)
{
    (void)e;
    if (s_device_keyboard) lv_obj_add_flag(s_device_keyboard, LV_OBJ_FLAG_HIDDEN);
}

static void cb_device_alias_ta_focused(lv_event_t *e)
{
    (void)e;
    if (!s_device_keyboard) return;
    lv_obj_remove_flag(s_device_keyboard, LV_OBJ_FLAG_HIDDEN);
    lv_keyboard_set_textarea(s_device_keyboard, s_device_alias_ta);
}

/* 2026-09-09(사용자 최종 설계 — "Alias도 Apply 버튼 넣고, 눌렀을 때만 적용, 안 누르고
 * 닫으면 적용 안 되게") — 측정주기/촬영주기와 동일한 [값][Apply] 패턴으로 정정. 이전의
 * "포커스 해제/닫기 시 자동저장" 방식은 전부 제거 — Apply를 누른 값만 저장됨 */
static void update_device_alias_apply_enabled(void)
{
    if (!s_device_alias_ta || !s_device_alias_apply_btn) return;
    bool changed = (strcmp(lv_textarea_get_text(s_device_alias_ta), s_device_alias_applied_text) != 0);
    if (changed) lv_obj_clear_state(s_device_alias_apply_btn, LV_STATE_DISABLED);
    else lv_obj_add_state(s_device_alias_apply_btn, LV_STATE_DISABLED);
}

static void cb_device_alias_ta_changed(lv_event_t *e)
{
    (void)e;
    update_device_alias_apply_enabled();
}

/* 2026-09-09(사용자 지적 — "주화면에는 표시가 안되고") — Apply된 순간이 유일한 커밋
 * 지점이므로, 여기서 저장과 동시에 주화면 목록도 갱신되게 강제(다음 refresh_dashboard()
 * 틱에서 dash_changed로 처리되어 Summary/Sensor/Camera 대시 목록이 전부 다시 그려짐 —
 * Alias 저장처럼 드문 조작이라 비용 무시 가능) */
static void cb_device_alias_apply_clicked(lv_event_t *e)
{
    (void)e;
    if (!s_device_alias_ta) return;
    const char *text = lv_textarea_get_text(s_device_alias_ta);
    device_config_set_alias(s_device_popup_node.mac, text);
    strncpy(s_device_alias_applied_text, text, sizeof(s_device_alias_applied_text) - 1);
    s_device_alias_applied_text[sizeof(s_device_alias_applied_text) - 1] = '\0';
    update_device_alias_apply_enabled();
    s_dash_count_prev = -1;  /* 강제 재생성 — force_camera/sensor_list_redraw()와 동일 원칙 */
}

static void cb_device_disconnect_confirm(void *ctx)
{
    node_hub_node_t *node = (node_hub_node_t *)ctx;
    node_hub_unpair(node->mac);
    teardown_device_popup();
}

static void cb_device_disconnect_clicked(lv_event_t *e)
{
    (void)e;
    char msg[64];
    snprintf(msg, sizeof(msg), "%s\n%s", s_device_popup_node.name, ui_str(STR_MSG_UNPAIR_CONFIRM));
    show_confirm_popup(msg, MODAL_KIND_NORMAL, cb_device_disconnect_confirm, &s_device_popup_node);
}

/* 2026-10-28(사용자 설계) — 완전히 지우기: 연결을 끊고 이 보드의 자리·센서·기록·설정(캠은 사진)을 지움 */
static void cb_device_forget_confirm(void *ctx)
{
    node_hub_node_t *node = (node_hub_node_t *)ctx;
    node_hub_forget_board(node->mac);
    teardown_device_popup();
}

static void cb_device_forget_clicked(lv_event_t *e)
{
    (void)e;
    static char *s_forget_msg = NULL;   /* PSRAM, 처음 쓸 때 */
    if (!s_forget_msg) s_forget_msg = heap_caps_malloc(200, MALLOC_CAP_SPIRAM);
    if (!s_forget_msg) return;
    snprintf(s_forget_msg, 200, ui_str(STR_MSG_FORGET_CONFIRM_FMT), s_device_popup_node.name);
    show_confirm_popup(s_forget_msg, MODAL_KIND_WARNING, cb_device_forget_confirm, &s_device_popup_node);
}

static void cb_close_device_popup(lv_event_t *e)
{
    (void)e;
    ESP_LOGD(TAG, "MEMDIAG device popup X tap t=%u", (unsigned)lv_tick_get());
    teardown_device_popup();
}

/* 2026-09-08(연결 기능 주화면 이관) — "연결됨" 대시 목록 행 탭 -> 개별설정 팝업. user_data는
 * 그 rebuild 세대의 행 인덱스(refresh_dashboard 참고) — s_*_dash_row_count 범위 밖이면
 * 이미 재생성된 뒤라 무시(방어) */
/* 2026-09-09(사용자 지시 — "팝업이 늦게 열리는 건지, 탭 이벤트를 씹었는지 구분이 안되니
 * 모니터링 할 필요가 있어") — 탭 수신 시각을 여기서, 팝업 완성 시각을 build_device_popup()
 * 끝에서 각각 로그로 남김. 이 로그가 아예 안 뜨면 탭 자체가 안 먹은 것, 이 로그는 뜨는데
 * 팝업 완성 로그와 시간차가 크면 진짜 느린 것 — 시리얼 캡처로 구분 가능해짐 */
static void cb_camera_dash_row_clicked(lv_event_t *e)
{
    lv_obj_t *row = lv_event_get_target(e);
    uintptr_t idx = (uintptr_t)lv_obj_get_user_data(row);
    ESP_LOGD(TAG, "MEMDIAG camera row tap t=%u idx=%u/%d", (unsigned)lv_tick_get(), (unsigned)idx, s_camera_dash_row_count);
    if ((int)idx >= s_camera_dash_row_count) return;
    build_device_popup(s_camera_dash_row_macs[idx], s_camera_dash_row_names[idx], false);
}

static void cb_sensor_dash_row_clicked(lv_event_t *e)
{
    lv_obj_t *row = lv_event_get_target(e);
    uintptr_t idx = (uintptr_t)lv_obj_get_user_data(row);
    ESP_LOGD(TAG, "MEMDIAG sensor row tap t=%u idx=%u/%d", (unsigned)lv_tick_get(), (unsigned)idx, s_sensor_dash_row_count);
    if ((int)idx >= s_sensor_dash_row_count) return;
    build_device_popup(s_sensor_dash_row_macs[idx], s_sensor_dash_row_names[idx], true);
}

static void teardown_device_popup(void)
{
    if (!s_device_popup) return;
    /* 2026-09-09(사용자 최종 설계 — "안 누르고 닫으면 적용시키지 않도록") — 자동저장 없음,
     * Apply 안 누른 편집 내용은 그냥 버려짐(측정주기/촬영주기와 동일 원칙) */
    /* 2026-09-09(사용자 지적 — "X로 닫았을 때 키보드 안닫혀", 이어서 "탭해도 키보드 안떠") —
     * s_device_keyboard는 s_device_popup의 자식이 아니라 화면(lv_screen_active()) 직속
     * 형제라 팝업만 지우면 안 지워지는 것도 문제였지만, 숨기기만 하고 재사용하면 그
     * 키보드는 화면의 "오래된" 자식으로 남아서 다음에 새로 만들어지는 팝업(더 나중에 추가된
     * 자식이라 위에 그려짐)에 가려짐 — 숨김을 풀어도 화면상 안 보임. WiFi 비번 입력창의
     * s_wifi_keyboard와 동일하게 완전히 삭제(다음 사용 때 새로 만들어져 항상 최상단) */
    if (s_device_keyboard) { lv_obj_delete(s_device_keyboard); s_device_keyboard = NULL; }
    lv_obj_delete(s_device_popup);
    s_device_popup = NULL;
    s_device_popup_title = NULL;
    s_device_alias_ta = NULL;
    s_device_alias_apply_btn = NULL;
    /* 2026-09-08 — 측정주기 위젯도 이 팝업 자식이라 팝업과 함께 사라짐, 핸들 NULL로
     * 정리(build_option_tab 등 다른 곳의 기존 teardown 패턴과 동일) */
    s_sens_measure_dd = NULL;
    s_sens_measure_label = NULL;
    /* 2026-09-18 — 촬영주기/AGC/AEC/XCLK 위젯도 이 팝업 자식(카메라일 때만 생성됨) */
    s_capture_interval_dd = NULL;
    s_capture_interval_label = NULL;
    s_light_test_sw = NULL;
    s_light_left_lbl = NULL;
    if (s_light_left_timer) { lv_timer_delete(s_light_left_timer); s_light_left_timer = NULL; }
    s_auto_img_switch = NULL;
    s_auto_img_label = NULL;
    s_man_box = NULL;
    for (int i = 0; i < DEVICE_CONFIG_MAN_COUNT; i++) s_man_lbl[i] = NULL;
    s_xclk_dd = NULL;
    s_xclk_label = NULL;

    s_device_disconnect_btn = NULL;
    /* 다음에 팝업이 다시 열릴 때(같은 mac이라도) select_sensor()가 무조건 새 위젯을
     * 다시 동기화하도록 강제 — 아래 build_device_popup() 참고 */
    s_has_selected_sensor = false;

    ESP_LOGD(TAG, "MEMDIAG device popup closed t=%u", (unsigned)lv_tick_get());
}

/* 2026-09-29(사용자 지시 — 요약 판넬의 임시 캠 LED 스위치를 카메라 팝업으로 옮겨 계속 유지) — 이 팝업의 카메라에만
 * CAM_LIGHT_SET을 CASK 할일 큐에 넣음(Live 모드면 1초 안팎에 전달) */
static void cb_cam_light_test_switch(lv_event_t *e)
{
    lv_obj_t *sw = lv_event_get_target(e);
    bool on = lv_obj_has_state(sw, LV_STATE_CHECKED);
    esp_now_cam_light_t msg = { .version = ESP_NOW_LINK_VERSION, .msg_type = ESP_NOW_MSG_CAM_LIGHT_SET, .on = on ? 1 : 0 };
    static const uint8_t s_light_ack_types[] = { ESP_NOW_MSG_CAM_LIGHT_ACK };
    node_hub_set_cam_light(s_device_popup_node.mac, on);
    node_hub_queue_action(s_device_popup_node.mac, &msg, sizeof(msg), s_light_ack_types, 1, 500, 3, "Cam light");
    ESP_LOGI(TAG, "Cam light %s -> %s queued", on ? "on" : "off", s_device_popup_node.name);
    light_left_refresh();
}

/* 2026-11-23(사용자 지시 — "30초 후 꺼진다는 표현과 카운팅") — 꺼져 있으면 상한, 켜져 있으면 남은 초(콘이 캠의 켜기 ACK부터 셈) */
static void light_left_refresh(void)
{
    if (!s_light_left_lbl) return;
    int left = node_hub_get_cam_light_left_s(s_device_popup_node.mac);
    lv_label_set_text_fmt(s_light_left_lbl, ui_str(STR_FMT_LIGHT_OFF_IN), left < 0 ? ESP_NOW_CAM_LIGHT_TEST_MAX_SEC : left);
}
static void cb_light_left_timer(lv_timer_t *t)
{
    (void)t;
    light_left_refresh();
}

/* 2026-10-20(사용자 결정) — 캠이 알려 온 조명 상태를 열려 있는 장치 팝업의 스위치에 반영(LVGL 태스크에서) */
typedef struct { uint8_t mac[6]; bool on; } cam_light_evt_t;
static void ui_apply_cam_light(void *arg)
{
    cam_light_evt_t *ev = (cam_light_evt_t *)arg;
    if (s_light_test_sw && memcmp(s_device_popup_node.mac, ev->mac, 6) == 0) {
        if (ev->on) lv_obj_add_state(s_light_test_sw, LV_STATE_CHECKED);
        else lv_obj_remove_state(s_light_test_sw, LV_STATE_CHECKED);
        light_left_refresh();
    }
    heap_caps_free(ev);
}

void ui_main_on_cam_light(const uint8_t *mac, bool on)
{
    cam_light_evt_t *ev = heap_caps_malloc(sizeof(*ev), MALLOC_CAP_SPIRAM);
    if (!ev) return;
    memcpy(ev->mac, mac, 6);
    ev->on = on;
    ui_post(ui_apply_cam_light, ev);
}

/* 2026-10-13(사용자 지시) — 센서 보정 초기화(SCD41): 확인 창 → CASK 할일 큐(센스가 깨어나면 실행, 결과는 알림 목록) */
static void cb_sens_calib_reset_confirm(void *ctx)
{
    node_hub_node_t *node = (node_hub_node_t *)ctx;
    node_hub_sens_calib_reset(node->mac);
    show_toast(ui_str(STR_MSG_CALIB_RESET_QUEUED), lv_palette_main(LV_PALETTE_BLUE));
}

static void cb_sens_calib_reset_clicked(lv_event_t *e)
{
    (void)e;
    char msg[160];
    snprintf(msg, sizeof(msg), "%s\n%s", s_device_popup_node.name, ui_str(STR_MSG_CALIB_RESET_CONFIRM));
    show_confirm_popup(msg, MODAL_KIND_WARNING, cb_sens_calib_reset_confirm, &s_device_popup_node);
}

static void build_device_popup(const uint8_t *mac, const char *name, bool is_sensor)
{
    if (s_device_popup) return;  /* 이미 열려있음 */

    memcpy(s_device_popup_node.mac, mac, 6);
    strncpy(s_device_popup_node.name, name ? name : "", sizeof(s_device_popup_node.name) - 1);
    s_device_popup_node.name[sizeof(s_device_popup_node.name) - 1] = '\0';
    s_device_popup_is_sensor = is_sensor;

    lv_obj_t *popup = create_page_popup();
    s_device_popup = popup;
    const char *alias = device_config_get_alias_display(mac);  /* 10-05 — 콘 화면은 로마자(그대로 Apply하면 안 바뀜 — 아래) */
    /* 2026-09-09(사용자 지시 — "팝업 제목은 Sensor/Camera로 고정") — 어떤 장치를 열든
     * 제목은 판넬 종류로 고정, Alias/장치명은 본문에만 표시 */
    add_page_popup_header(popup, ui_str(is_sensor ? STR_GROUP_SENSOR : STR_GROUP_CAMERA),
                           cb_close_device_popup, &s_device_popup_title);
    lv_obj_set_style_pad_hor(popup, 12, 0);

    /* 2026-09-09(사용자 설계 — "장치명 - 공백 - Alias: 텍스트 입력창으로 바꿔") — 한 줄:
     * [장치명] ... [Alias: 입력창] */
    lv_obj_t *alias_row = lv_obj_create(popup);
    lv_obj_set_size(alias_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(alias_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(alias_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(alias_row, 0, 0);
    lv_obj_set_style_pad_all(alias_row, 0, 0);
    lv_obj_set_style_pad_column(alias_row, 12, 0);

    lv_obj_t *orig_name_lbl = lv_label_create(alias_row);
    lv_label_set_text(orig_name_lbl, s_device_popup_node.name);
    lv_obj_set_style_text_font(orig_name_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *alias_cluster = lv_obj_create(alias_row);
    lv_obj_set_flex_grow(alias_cluster, 1);
    lv_obj_set_height(alias_cluster, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(alias_cluster, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(alias_cluster, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(alias_cluster, 0, 0);
    lv_obj_set_style_pad_all(alias_cluster, 0, 0);
    lv_obj_set_style_pad_column(alias_cluster, 6, 0);

    lv_obj_t *alias_lbl = lv_label_create(alias_cluster);
    lv_label_set_text_fmt(alias_lbl, "%s:", ui_str(STR_LABEL_ALIAS));
    lv_obj_set_style_text_font(alias_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_device_alias_ta = lv_textarea_create(alias_cluster);
    lv_textarea_set_one_line(s_device_alias_ta, true);
    lv_textarea_set_max_length(s_device_alias_ta, DEVICE_CONFIG_ALIAS_FIT_LETTERS);   /* 2026-11-14(사용자 결정) — 8자 이내 */
    lv_textarea_set_placeholder_text(s_device_alias_ta, s_device_popup_node.name);
    if (alias[0] != '\0') lv_textarea_set_text(s_device_alias_ta, alias);
    lv_obj_set_flex_grow(s_device_alias_ta, 1);
    lv_obj_set_style_text_font(s_device_alias_ta, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_device_alias_ta, cb_device_alias_ta_focused, LV_EVENT_FOCUSED, NULL);
    /* 2026-09-09(사용자 지적 — "키보드 감춤 후 텍스트창 탭해도 다시 안 나와") — 이미
     * 포커스된 상태로 키보드만 숨긴 경우, 다시 탭해도 FOCUSED가 재발화 안 됨(이미
     * 포커스 상태라). CLICKED는 포커스 여부와 무관하게 탭마다 뜨므로 같이 등록 —
     * cb_device_alias_ta_focused 자체는 이벤트 종류를 안 가리므로 그대로 재사용 가능 */
    lv_obj_add_event_cb(s_device_alias_ta, cb_device_alias_ta_focused, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_device_alias_ta, cb_device_alias_ta_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 2026-09-09(사용자 최종 설계) — 측정주기/촬영주기와 동일한 Apply 버튼. applied_text를
     * 현재 저장값으로 초기화해두면 이 시점엔 텍스트와 같으니 자동으로 비활성 상태로 시작 */
    /* 2026-10-05 — 기준은 칸에 실제로 들어간 글자(로마자, 31자에서 잘릴 수 있음) — 손대지 않으면 Apply가 꺼져 있어 한글 별명을 덮어쓰지 않음 */
    strncpy(s_device_alias_applied_text, lv_textarea_get_text(s_device_alias_ta), sizeof(s_device_alias_applied_text) - 1);
    s_device_alias_applied_text[sizeof(s_device_alias_applied_text) - 1] = '\0';
    s_device_alias_apply_btn = lv_button_create(alias_cluster);
    lv_obj_add_event_cb(s_device_alias_apply_btn, cb_device_alias_apply_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_add_state(s_device_alias_apply_btn, LV_STATE_DISABLED);
    lv_obj_t *alias_apply_lbl = lv_label_create(s_device_alias_apply_btn);
    lv_label_set_text(alias_apply_lbl, ui_str(STR_BTN_APPLY));
    lv_obj_set_style_text_font(alias_apply_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    /* 2026-11-14(사용자 결정) — 입력칸 아래 안내 "8자 이내"(오른쪽 맞춤, 흐린 글씨) */
    lv_obj_t *alias_hint = lv_label_create(popup);
    lv_obj_set_width(alias_hint, LV_PCT(100));
    lv_label_set_text(alias_hint, ui_str(STR_HINT_ALIAS_LEN));
    lv_obj_set_style_text_font(alias_hint, ui_font_get(UI_FONT_SIZE_12), 0);
    lv_obj_set_style_text_align(alias_hint, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_add_style(alias_hint, &style_text_muted, 0);

    if (!s_device_keyboard) {
        s_device_keyboard = lv_keyboard_create(lv_screen_active());
        lv_obj_add_event_cb(s_device_keyboard, cb_device_keyboard_hide, LV_EVENT_READY, NULL);
        lv_obj_add_event_cb(s_device_keyboard, cb_device_keyboard_hide, LV_EVENT_CANCEL, NULL);
    }
    lv_obj_add_flag(s_device_keyboard, LV_OBJ_FLAG_HIDDEN);  /* 텍스트박스 포커스 전까진 숨김 */

    /* 측정주기 행(센서만) — 예전 설정탭 sens_measure_row와 완전히 동일한 위젯 구성/이벤트,
     * 자리만 이 팝업 안으로 옮김 */
    if (is_sensor) {
        lv_obj_t *sens_measure_row = lv_obj_create(popup);
        lv_obj_set_size(sens_measure_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(sens_measure_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(sens_measure_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(sens_measure_row, 0, 0);
        lv_obj_set_style_pad_all(sens_measure_row, 0, 0);

        s_sens_measure_label = lv_label_create(sens_measure_row);
        lv_label_set_text(s_sens_measure_label, ui_str(STR_LABEL_SENS_MEASURE_INTERVAL));
        lv_obj_set_style_text_font(s_sens_measure_label, ui_font_get(UI_FONT_SIZE_18), 0);

        s_sens_measure_dd = lv_dropdown_create(sens_measure_row);  /* 2026-09-27 — 적용 버튼 없음, 선택 즉시 저장 */
        lv_obj_set_style_pad_ver(s_sens_measure_dd, 7, 0);
        lv_dropdown_set_options(s_sens_measure_dd, ui_str(STR_OPT_SENS_MEASURE_INTERVAL_LIST));
        lv_obj_set_style_text_font(s_sens_measure_dd, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_text_font(lv_dropdown_get_list(s_sens_measure_dd), ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_add_event_cb(s_sens_measure_dd, cb_sens_measure_interval_changed, LV_EVENT_VALUE_CHANGED, NULL);

        select_sensor(mac);  /* s_has_selected_sensor가 teardown에서 false로 리셋돼있어 항상 재동기화 */
    } else {
        /* 2026-09-18(사용자 지시 — "카메라 관련 설정들을... 캠마다 다르게 설정할 수 있도록")
         * — 촬영주기/AGC/AEC/XCLK, 예전 설정탭 "영상" 그룹박스와 동일한 위젯 구성/이벤트,
         * mac별 device_config getter로 이 카메라만의 값을 읽음 */
        /* 2026-09-27(전체화면 팝업 규칙) — 적용 버튼 없음, 바꾸는 즉시 저장(cb_cam_*_changed) */

        lv_obj_t *capture_row = lv_obj_create(popup);
        lv_obj_set_size(capture_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(capture_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(capture_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(capture_row, 0, 0);
        lv_obj_set_style_pad_all(capture_row, 0, 0);

        s_capture_interval_label = lv_label_create(capture_row);
        lv_label_set_text(s_capture_interval_label, ui_str(STR_LABEL_CAPTURE_INTERVAL));
        lv_obj_set_style_text_font(s_capture_interval_label, ui_font_get(UI_FONT_SIZE_18), 0);

        s_capture_interval_dd = lv_dropdown_create(capture_row);
        lv_obj_set_style_pad_ver(s_capture_interval_dd, 7, 0);
        lv_dropdown_set_options(s_capture_interval_dd, ui_str(STR_OPT_CAPTURE_INTERVAL_LIST));
        int cap_idx = find_value_index(s_capture_interval_values,
            sizeof(s_capture_interval_values) / sizeof(s_capture_interval_values[0]), device_config_get_cam_capture_interval_sec(mac));
        lv_dropdown_set_selected(s_capture_interval_dd, (uint16_t)(cap_idx >= 0 ? cap_idx : 0));
        lv_obj_set_style_text_font(s_capture_interval_dd, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_text_font(lv_dropdown_get_list(s_capture_interval_dd), ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_add_event_cb(s_capture_interval_dd, cb_cam_capture_changed, LV_EVENT_VALUE_CHANGED, NULL);

        lv_obj_t *xclk_row = lv_obj_create(popup);
        lv_obj_set_size(xclk_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(xclk_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(xclk_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(xclk_row, 0, 0);
        lv_obj_set_style_pad_all(xclk_row, 0, 0);

        s_xclk_label = lv_label_create(xclk_row);
        lv_label_set_text(s_xclk_label, ui_str(STR_LABEL_XCLK));
        lv_obj_set_style_text_font(s_xclk_label, ui_font_get(UI_FONT_SIZE_18), 0);

        s_xclk_dd = lv_dropdown_create(xclk_row);
        lv_obj_set_style_pad_ver(s_xclk_dd, 7, 0);
        lv_dropdown_set_options(s_xclk_dd, ui_str(STR_OPT_XCLK_LIST));
        int xclk_idx = find_value_index(s_xclk_values, sizeof(s_xclk_values) / sizeof(s_xclk_values[0]),
                                        device_config_get_xclk_mhz(mac));
        lv_dropdown_set_selected(s_xclk_dd, (uint16_t)(xclk_idx >= 0 ? xclk_idx : 0));
        lv_obj_set_style_text_font(s_xclk_dd, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_set_style_text_font(lv_dropdown_get_list(s_xclk_dd), ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_add_event_cb(s_xclk_dd, cb_cam_xclk_changed, LV_EVENT_VALUE_CHANGED, NULL);

        /* 2026-10-21(사용자 설계 — AI 학습용 고정 촬영) — "자동 노출/색" 하나로 AGC·AEC·AWB를 함께 켜고 끔(예전 AGC·AEC 스위치와
         * 같은 날 넣은 화이트밸런스 선택을 대신함). 끄면 아래 수동값을 씀 — 글자 입력이라 적용 버튼(전체화면 팝업 규칙) */
        lv_obj_t *auto_row = lv_obj_create(popup);
        lv_obj_set_size(auto_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(auto_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(auto_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(auto_row, 0, 0);
        lv_obj_set_style_pad_all(auto_row, 0, 0);

        s_auto_img_label = lv_label_create(auto_row);
        lv_label_set_text(s_auto_img_label, ui_str(STR_LABEL_AUTO_IMAGE));
        lv_obj_set_style_text_font(s_auto_img_label, ui_font_get(UI_FONT_SIZE_18), 0);

        s_auto_img_switch = lv_switch_create(auto_row);
        bool auto_img = device_config_get_cam_auto_image(mac);
        if (auto_img) lv_obj_add_state(s_auto_img_switch, LV_STATE_CHECKED);
        lv_obj_add_event_cb(s_auto_img_switch, cb_cam_auto_img_changed, LV_EVENT_VALUE_CHANGED, NULL);

        /* 수동값 — 첫 줄 노출·게인, 둘째 줄 AWB R·G·B(사용자 10-21: "AWB는 한 줄에") */
        s_man_box = lv_obj_create(popup);
        lv_obj_set_size(s_man_box, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(s_man_box, LV_FLEX_FLOW_COLUMN);
        lv_obj_set_style_border_width(s_man_box, 0, 0);
        lv_obj_set_style_pad_all(s_man_box, 0, 0);
        lv_obj_set_style_pad_row(s_man_box, 8, 0);
        uint16_t mv[DEVICE_CONFIG_MAN_COUNT];
        device_config_get_cam_manual(mac, mv);
        lv_obj_t *man_rows[2];
        for (int r = 0; r < 2; r++) {
            man_rows[r] = lv_obj_create(s_man_box);
            lv_obj_set_size(man_rows[r], LV_PCT(100), LV_SIZE_CONTENT);
            lv_obj_set_flex_flow(man_rows[r], LV_FLEX_FLOW_ROW);
            lv_obj_set_flex_align(man_rows[r], LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
            lv_obj_set_style_border_width(man_rows[r], 0, 0);
            lv_obj_set_style_pad_all(man_rows[r], 0, 0);
            lv_obj_set_style_pad_column(man_rows[r], 10, 0);
        }
        lv_obj_t *awb_lbl = lv_label_create(man_rows[1]);
        lv_label_set_text(awb_lbl, ui_str(STR_LABEL_MAN_AWB));
        lv_obj_set_style_text_font(awb_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
        for (int i = 0; i < DEVICE_CONFIG_MAN_COUNT; i++) {
            lv_obj_t *row = man_rows[i < 2 ? 0 : 1];
            lv_obj_t *l = lv_label_create(row);
            lv_label_set_text(l, ui_str(s_man_label_ids[i]));
            lv_obj_set_style_text_font(l, ui_font_get(UI_FONT_SIZE_18), 0);
            char t[12];
            man_value_text(i, mv[i], t, sizeof(t));
            s_man_lbl[i] = lv_label_create(row);
            lv_label_set_text(s_man_lbl[i], t);
            lv_obj_set_style_text_font(s_man_lbl[i], ui_font_get(UI_FONT_SIZE_18), 0);
            style_inverted_control(s_man_lbl[i]);
            lv_obj_add_flag(s_man_lbl[i], LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_event_cb(s_man_lbl[i], cb_man_value_tap, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        }
        if (auto_img) lv_obj_add_flag(s_man_box, LV_OBJ_FLAG_HIDDEN);

    }

    /* 연결끊기 버튼 — 맨 아래, 위험한 조작이라 확인팝업 거침(cb_device_disconnect_clicked).
     * 2026-09-29(사용자 지시) — 카메라면 같은 줄 왼쪽에 조명 시험 On/Off, 연결끊기는 오른쪽 정렬 */
    lv_obj_t *disconnect_parent = popup;
    if (!is_sensor) {
        lv_obj_t *bottom_row = lv_obj_create(popup);
        lv_obj_set_size(bottom_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(bottom_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(bottom_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(bottom_row, 0, 0);
        lv_obj_set_style_pad_all(bottom_row, 0, 0);

        lv_obj_t *light_cluster = lv_obj_create(bottom_row);
        lv_obj_set_size(light_cluster, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(light_cluster, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(light_cluster, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(light_cluster, 0, 0);
        lv_obj_set_style_pad_all(light_cluster, 0, 0);
        lv_obj_set_style_pad_column(light_cluster, 12, 0);

        lv_obj_t *light_lbl = lv_label_create(light_cluster);
        lv_label_set_text(light_lbl, ui_str(STR_LABEL_LIGHT_TEST));
        lv_obj_set_style_text_font(light_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_obj_t *light_sw = lv_switch_create(light_cluster);
        if (node_hub_get_cam_light(mac)) lv_obj_add_state(light_sw, LV_STATE_CHECKED);   /* 2026-10-20 — 캠 실제 상태 */
        lv_obj_add_event_cb(light_sw, cb_cam_light_test_switch, LV_EVENT_VALUE_CHANGED, NULL);
        s_light_test_sw = light_sw;
        s_light_left_lbl = lv_label_create(light_cluster);
        lv_obj_add_style(s_light_left_lbl, &style_text_muted, 0);
        lv_obj_set_style_text_font(s_light_left_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
        light_left_refresh();
        if (!s_light_left_timer) s_light_left_timer = lv_timer_create(cb_light_left_timer, 1000, NULL);

        disconnect_parent = bottom_row;
    } else if (sens_kind_store_get(mac) == SENSOR_KIND_SCD41) {
        /* 2026-10-13(사용자 지시) — SCD41 센서면 같은 줄 왼쪽에 보정 초기화, 연결끊기는 오른쪽(카메라 조명 시험 줄과 같은 배치) */
        lv_obj_t *bottom_row = lv_obj_create(popup);
        lv_obj_set_size(bottom_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(bottom_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(bottom_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(bottom_row, 0, 0);
        lv_obj_set_style_pad_all(bottom_row, 0, 0);

        lv_obj_t *calib_btn = lv_button_create(bottom_row);
        lv_obj_add_event_cb(calib_btn, cb_sens_calib_reset_clicked, LV_EVENT_CLICKED, NULL);
        lv_obj_t *calib_lbl = lv_label_create(calib_btn);
        lv_label_set_text(calib_lbl, ui_str(STR_BTN_CALIB_RESET));
        lv_obj_set_style_text_font(calib_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

        disconnect_parent = bottom_row;
    }
    /* 2026-10-28(사용자 설계 — 고정 자리) — 연결끊기 왼쪽에 "완전히 지우기"(자리·기록·설정까지, 되돌릴 수 없어 경고 확인) */
    lv_obj_t *end_cluster = lv_obj_create(disconnect_parent);
    lv_obj_set_size(end_cluster, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(end_cluster, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(end_cluster, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(end_cluster, 0, 0);
    lv_obj_set_style_pad_all(end_cluster, 0, 0);
    lv_obj_set_style_pad_column(end_cluster, 12, 0);
    lv_obj_t *forget_btn = lv_button_create(end_cluster);
    lv_obj_add_event_cb(forget_btn, cb_device_forget_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *forget_lbl = lv_label_create(forget_btn);
    lv_label_set_text(forget_lbl, ui_str(STR_BTN_FORGET));
    lv_obj_set_style_text_font(forget_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_t *disconnect_btn = lv_button_create(end_cluster);
    s_device_disconnect_btn = disconnect_btn;
    lv_obj_set_style_bg_color(disconnect_btn, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_add_event_cb(disconnect_btn, cb_device_disconnect_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_t *disconnect_lbl = lv_label_create(disconnect_btn);
    lv_label_set_text(disconnect_lbl, ui_str(STR_BTN_DISCONNECT));
    lv_obj_set_style_text_font(disconnect_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    ESP_LOGD(TAG, "MEMDIAG device popup built t=%u", (unsigned)lv_tick_get());
}

/* ════════════════════════════════════════════════════════════
 * SR(Power Control) 릴레이 설정 팝업(2026-09-16, 순수 대화로 설계)
 * ════════════════════════════════════════════════════════════ */

static const sensor_channel_type_t s_relay_chan_type_values[] = { SENSOR_CHAN_TEMP_C, SENSOR_CHAN_CO2_PPM };
/* 2026-09-18(사용자 지시 — "자유로울 필요가 없어보여서 드랍다운이 좋겠어") — 자유입력
 * 텍스트박스 대신 프리셋 드랍다운. 디폴트(5, 60)가 둘 다 목록 안에 있음(모델-뷰-Dirty
 * 원칙 — 디폴트가 프리셋에 없어서 생기던 오늘의 버그들과 같은 실수 반복 방지) */
static const uint32_t s_relay_trend_sample_values[] = { 3, 5, 10 };
static const uint32_t s_relay_min_hold_values[] = { 30, 60, 180, 300 };
static const ui_str_id_t s_relay_unit_values[] = { STR_UNIT_TEMP, STR_UNIT_CO2 };

/* 2026-09-18(사용자 지시 — "상한이 센서 스펙에 달려있어") — 롤러 상/하한은 실제 부착
 * 가능한 센서의 공식 데이터시트 스펙을 따름:
 *  - SHT45(Fine): 전체 동작범위 -40~125°C, 0~100%RH(Sensirion SHT4x 데이터시트)
 *  - SCD41(Basic, 부가 온습도 리포트): 동작범위 -10~60°C, CO2 측정범위 400~5000ppm
 * 다만 온도 하한은 "실사용에서 0도 이하를 쓸 일이 없다"(사용자 지시)는 이유로 센서 스펙과
 * 무관하게 항상 0.0 고정. 습도는 채널 목록엔 아직 없지만("향후 포함") 같은 표를 그대로
 * 확장하면 되게 함수 형태로 둠 — SCD41의 습도 스펙은 미확인이라 임시로 SHT45와 동일하게 둠 */
typedef struct { float min_v, max_v, step; int decimals; } relay_roller_spec_t;
static relay_roller_spec_t relay_roller_spec_for_channel(sensor_channel_type_t chan, bool precise)
{
    if (chan == SENSOR_CHAN_CO2_PPM) {
        relay_roller_spec_t s = { 400.0f, 5000.0f, 10.0f, 0 };  /* SCD41 측정범위 */
        return s;
    }
    /* 2026-10-03(사용자 지시 — "온도 정수 범위는 0~90이면 충분") — 정밀 센서도 90까지. 기본(SCD41)은 사양상 60 그대로 */
    float max_v = precise ? 90.0f : 60.0f;  /* Fine(SHT45, 사양 125)=90, Basic(SCD41)=60 */
    relay_roller_spec_t s = { 0.0f, max_v, 0.1f, 1 };  /* 온도/습도 공통: 소수 1자리(0.0) */
    return s;
}

/* 2026-10-03(사용자 지시 — "오차 정수는 0~5면 충분") — 오차 상한을 값 상한과 따로 둠(예전엔 값 상한과 같았음).
 * 온도: 정수 0~5 + 소수 1자리 → 5.9. CO2는 지시 없음 — 예전처럼 값 상한 */
static float relay_margin_max_for_channel(sensor_channel_type_t chan, bool precise)
{
    if (chan == SENSOR_CHAN_CO2_PPM) return relay_roller_spec_for_channel(chan, precise).max_v;
    return 5.9f;
}

/* 2026-09-17(사용자 지시 — "OnOff=On, 계열=온도, Up/Below=Up, 온도값 20도, 온도오차 2도,
 * 이산화탄소값 1500, 오차 50... 습도값 85, 오차 5도 포함", "사용자가 지정한 적이 없으면
 * 디폴트가 뜨는 거지") — 아직 이 채널에 값을 지정한 적이 없을 때(최초 로드, 또는 채널
 * 드랍다운을 이 채널로 바꿨을 때) 보여줄 중심값/오차 디폴트. 습도는 채널 목록엔 아직 없지만
 * "향후 포함" 대비 표만 미리 채워둠 */
static void relay_default_center_margin_for_channel(sensor_channel_type_t chan, float *center, float *margin)
{
    if (chan == SENSOR_CHAN_CO2_PPM) { *center = 1500.0f; *margin = 50.0f; return; }
    if (chan == SENSOR_CHAN_HUMI_PCT) { *center = 85.0f; *margin = 5.0f; return; }
    *center = 20.0f; *margin = 2.0f;  /* 온도 디폴트 */
}

static void cb_relay_ta_focused(lv_event_t *e)
{
    lv_obj_t *ta = lv_event_get_target(e);
    if (!s_relay_keyboard) return;
    lv_keyboard_set_textarea(s_relay_keyboard, ta);
    lv_obj_remove_flag(s_relay_keyboard, LV_OBJ_FLAG_HIDDEN);
}

static void cb_relay_text_ta_focused(lv_event_t *e)
{
    if (s_relay_keyboard) lv_keyboard_set_mode(s_relay_keyboard, LV_KEYBOARD_MODE_TEXT_LOWER);
    cb_relay_ta_focused(e);
}

static void cb_relay_keyboard_hide(lv_event_t *e)
{
    (void)e;
    if (s_relay_keyboard) lv_obj_add_flag(s_relay_keyboard, LV_OBJ_FLAG_HIDDEN);
}

static void cb_relay_alias_ta_changed(lv_event_t *e)
{
    (void)e;
    const char *cur = lv_textarea_get_text(s_relay_alias_ta);
    bool changed = strcmp(cur, s_relay_alias_applied_text) != 0;
    if (changed) lv_obj_remove_state(s_relay_alias_apply_btn, LV_STATE_DISABLED);
    else lv_obj_add_state(s_relay_alias_apply_btn, LV_STATE_DISABLED);
}

static void cb_relay_alias_apply_clicked(lv_event_t *e)
{
    (void)e;
    if (s_relay_popup_idx < 0) return;
    power_relay_config_t cfg = *power_relay_get_config(s_relay_popup_idx);
    const char *text = lv_textarea_get_text(s_relay_alias_ta);
    strncpy(cfg.alias, text, sizeof(cfg.alias) - 1);
    cfg.alias[sizeof(cfg.alias) - 1] = '\0';
    power_relay_set_config(s_relay_popup_idx, &cfg);
    strncpy(s_relay_alias_applied_text, cfg.alias, sizeof(s_relay_alias_applied_text) - 1);
    s_relay_alias_applied_text[sizeof(s_relay_alias_applied_text) - 1] = '\0';
    lv_obj_add_state(s_relay_alias_apply_btn, LV_STATE_DISABLED);
    /* alias는 별도 Apply라 s_relay_form/스냅샷엔 안 반영돼 있었음 — 그대로 두면 본
     * Apply(cb_relay_apply_clicked)가 편집용 모델을 그대로 저장할 때 방금 적용한 alias를
     * 옛 값으로 덮어쓰고, dirty 판정도 이 필드 때문에 계속 어긋남 — 둘 다 동기화 */
    strncpy(s_relay_form.alias, cfg.alias, sizeof(s_relay_form.alias) - 1);
    s_relay_form.alias[sizeof(s_relay_form.alias) - 1] = '\0';
    strncpy(s_relay_popup_snapshot.alias, cfg.alias, sizeof(s_relay_popup_snapshot.alias) - 1);
    s_relay_popup_snapshot.alias[sizeof(s_relay_popup_snapshot.alias) - 1] = '\0';
}

/* 소스=장치일 때만 보이는 장치 드랍다운 — 지금 선택된 채널(온도/CO2)을 실제로 보고하는
 * 페어링 이력 있는 Sens 노드만 후보로 나열(find_node_name_by_mac()과 동일 소스라 잠든
 * 장치도 잡힘) */
static void relay_rebuild_device_dropdown(void)
{
    if (!s_relay_device_dd) return;
    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    if (chan_idx >= sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) chan_idx = 0;
    uint8_t want_chan = (uint8_t)s_relay_chan_type_values[chan_idx];

    node_hub_node_t nodes[NODE_HUB_MAX_NODES];
    int total = node_hub_get_nodes(HUB_NODE_KIND_SENS, nodes, NODE_HUB_MAX_NODES);
    char options[NODE_HUB_MAX_NODES * (ESP_NOW_LINK_NAME_LEN + 1) + 1];
    options[0] = '\0';
    s_relay_device_dd_count = 0;
    for (int i = 0; i < total && s_relay_device_dd_count < NODE_HUB_MAX_NODES; i++) {
        bool has_chan = false;
        for (int c = 0; c < nodes[i].chan_count; c++) {
            if (nodes[i].chan_type[c] == want_chan) { has_chan = true; break; }
        }
        if (!has_chan) continue;
        const char *alias = device_config_get_alias_display(nodes[i].mac);  /* 10-05 — 콘 화면은 로마자 */
        const char *disp = (alias[0] != '\0') ? alias : nodes[i].name;
        if (s_relay_device_dd_count > 0) strncat(options, "\n", sizeof(options) - strlen(options) - 1);
        strncat(options, disp, sizeof(options) - strlen(options) - 1);
        memcpy(s_relay_device_dd_macs[s_relay_device_dd_count], nodes[i].mac, 6);
        s_relay_device_dd_count++;
    }
    if (s_relay_device_dd_count == 0) {
        lv_dropdown_set_options(s_relay_device_dd, ui_str(STR_MSG_NO_SOURCE_DEVICE));
        ui_dropdown_apply_variable_width(s_relay_device_dd, ui_str(STR_MSG_NO_SOURCE_DEVICE));
    } else {
        lv_dropdown_set_options(s_relay_device_dd, options);
        ui_dropdown_apply_variable_width(s_relay_device_dd, options);
    }
}

/* 2026-09-18(Manual Override) — Manual On이면 회색판넬 안의 모든 콘트롤을 비활성화(사용자
 * 지시: "이하 설정도 모두 Disable"). LVGL은 부모 DISABLED가 자식에 자동 전파 안 되므로
 * (lv_indev.c의 클릭가능판정이 대상 위젯 자기 상태만 봄) 알려진 위젯을 직접 나열해서 처리 */
static void relay_set_gray_panel_controls_disabled(bool disabled)
{
    if (s_relay_mode_dd) {   /* 2026-10-09 — 강제 중엔 방식도 비활성 */
        if (disabled) lv_obj_add_state(s_relay_mode_dd, LV_STATE_DISABLED);
        else lv_obj_remove_state(s_relay_mode_dd, LV_STATE_DISABLED);
    }
    lv_obj_t *widgets[] = {
        s_relay_action_word_dd, s_relay_chan_dd, s_relay_direction_word_dd,
        s_relay_value_lbl, s_relay_margin_lbl,
        s_relay_basedon_dd, s_relay_group_choice_dd, s_relay_device_dd, s_relay_source_stat_dd,
        s_relay_trend_switch, s_relay_trend_window_dd, s_relay_min_hold_dd,
    };
    for (size_t i = 0; i < sizeof(widgets) / sizeof(widgets[0]); i++) {
        if (!widgets[i]) continue;
        if (disabled) lv_obj_add_state(widgets[i], LV_STATE_DISABLED);
        else lv_obj_remove_state(widgets[i], LV_STATE_DISABLED);
    }
    /* trend_window_dd는 trend_switch 상태에 종속된 별도 규칙이 있어서, 블랭킷 재활성화 뒤
     * 다시 맞춤(트렌드가 꺼져있으면 재활성화 안 함) */
    if (!disabled && s_relay_trend_switch && s_relay_trend_window_dd &&
        !lv_obj_has_state(s_relay_trend_switch, LV_STATE_CHECKED)) {
        lv_obj_add_state(s_relay_trend_window_dd, LV_STATE_DISABLED);
    }
}

/* 2026-09-16(사용자 설계 — "AI On/Off"가 상세항목 표시를 좌우) — AI On이면 s_relay_advanced_box
 * 전체를 숨김(스마트 기본값으로 채움), AI Off면 보이고 그 안에서 다시 Based on(그룹/장치)에
 * 따라 그룹선택/장치선택 행이 서로 갈림. 그룹선택 행은 채널이 온도일 때만 의미가 있음
 * (CO2는 그룹이 Gas 하나뿐이라 고를 게 없음) */
static void relay_apply_row_visibility(void)
{
    /* 2026-10-09(사용자 설계) — 방식: 타이머면 타이머 칸만, 센서 AI면 동작·항목·조건, 센서 수동이면 고급 칸까지 */
    int mode = relay_mode_sel();
    bool ai_on = (mode == RELAY_MODE_SENSOR_AI);
    bool timer = (mode == RELAY_MODE_TIMER);
    bool sensor = relay_mode_is_sensor(mode);
    /* 2026-11-12 — 미설정이면 회색 판넬(조건·타이머 칸) 자체를 숨김 */
    if (s_relay_gray_panel) {
        if (mode == RELAY_MODE_UNSET) lv_obj_add_flag(s_relay_gray_panel, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_remove_flag(s_relay_gray_panel, LV_OBJ_FLAG_HIDDEN);
    }
    /* 강제 자동 해제는 강제(켬/끔)일 때만 고를 수 있음 */
    if (s_relay_ovr_rel_dd) {
        if (relay_ovr_sel() != 0) lv_obj_remove_state(s_relay_ovr_rel_dd, LV_STATE_DISABLED);
        else lv_obj_add_state(s_relay_ovr_rel_dd, LV_STATE_DISABLED);
    }
    lv_obj_t *sensor_rows[] = { s_relay_act_item_row, s_relay_sentence_row };
    for (size_t k = 0; k < sizeof(sensor_rows) / sizeof(sensor_rows[0]); k++) {
        if (!sensor_rows[k]) continue;
        if (!sensor) lv_obj_add_flag(sensor_rows[k], LV_OBJ_FLAG_HIDDEN);
        else lv_obj_remove_flag(sensor_rows[k], LV_OBJ_FLAG_HIDDEN);
    }
    if (s_relay_timer_box) {
        if (timer) lv_obj_remove_flag(s_relay_timer_box, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(s_relay_timer_box, LV_OBJ_FLAG_HIDDEN);
    }
    if (ai_on || !sensor) lv_obj_add_flag(s_relay_advanced_box, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_remove_flag(s_relay_advanced_box, LV_OBJ_FLAG_HIDDEN);

    uint16_t basedon_idx = lv_dropdown_get_selected(s_relay_basedon_dd);
    bool is_group = (basedon_idx == POWER_SRC_GROUP_STAT);

    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    bool is_temp = (chan_idx < sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) &&
                   (s_relay_chan_type_values[chan_idx] == SENSOR_CHAN_TEMP_C);

    if (is_group && is_temp) lv_obj_remove_flag(s_relay_group_choice_dd, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_relay_group_choice_dd, LV_OBJ_FLAG_HIDDEN);
    if (!is_group) lv_obj_remove_flag(s_relay_device_dd, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_relay_device_dd, LV_OBJ_FLAG_HIDDEN);

    bool manual_on = false;   /* 2026-10-09 — 강제는 방식 중 하나(판넬을 흐리게 하지 않음) */
    relay_set_gray_panel_controls_disabled(manual_on);
}

static void relay_format_value(char *buf, size_t buf_size, float v, int decimals)
{
    bool neg = v < 0.0f;
    float av = fabsf(v);
    if (decimals <= 0) {
        snprintf(buf, buf_size, "%s%d", neg ? "-" : "", (int)(av + 0.5f));
        return;
    }
    int whole = (int)av;
    int frac = (int)((av - (float)whole) * 10.0f + 0.5f);
    if (frac >= 10) { frac -= 10; whole += 1; }
    snprintf(buf, buf_size, "%s%d.%d", neg ? "-" : "", whole, frac);
}

static void relay_update_units(void)
{
    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    if (chan_idx >= sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) chan_idx = 0;
    lv_label_set_text(s_relay_unit_lbl, ui_str(s_relay_unit_values[chan_idx]));

    /* decimals만 쓰므로 precise 여부는 표시에 영향 없지만, 시그니처 일관성을 위해 현재
     * 모델값을 그대로 전달(2026-09-18) */
    if (!s_relay_chan_chosen) {   /* 2026-11-12(2-2) — 채널을 고르기 전엔 값 칸을 비움 */
        lv_label_set_text(s_relay_unit_lbl, "");
        lv_label_set_text(s_relay_value_lbl, "-");
        lv_label_set_text(s_relay_margin_lbl, "-");
        return;
    }
    relay_roller_spec_t spec = relay_roller_spec_for_channel(s_relay_chan_type_values[chan_idx], s_relay_form.precise);
    char buf[16];
    relay_format_value(buf, sizeof(buf), s_relay_center_value, spec.decimals);
    lv_label_set_text(s_relay_value_lbl, buf);
    relay_format_value(buf, sizeof(buf), s_relay_margin_value, spec.decimals);
    lv_label_set_text(s_relay_margin_lbl, buf);
}

/* 화면의 모든 콘트롤 현재값을 모델(s_relay_form)에 채워넣음 — Apply와 dirty판정이 모두
 * 이 함수 하나만 신뢰(2026-09-17 재설계). AI On/Off 여부에 따라 상세묶음 위젯을 읽을지
 * 스마트 기본값으로 채울지가 갈림 — cb_relay_apply_clicked()가 예전에 직접 하던 걸 그대로
 * 옮김 */
static void relay_apply_choices(power_relay_config_t *f, const ui_web_relay_choices_t *c);

static void relay_sync_form_from_widgets(void)
{
    if (!s_relay_chan_dd || !s_relay_direction_word_dd || !s_relay_action_word_dd) return;

    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    if (chan_idx >= sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) chan_idx = 0;
    s_relay_form.chan_type = s_relay_chan_type_values[chan_idx];

    /* 2026-09-18(Manual Override) — manual_override_on(방향)은 확인팝업에서만 정해지므로
     * 여기선 안 건드림. 모드 플래그만 스위치 상태와 항상 일치시켜둠(방어적 동기화) */
    {   /* 2026-11-12 — 강제(맨 위 칸, 방식과 따로): 해제 / 켬 / 끔 + 자동 해제 */
        bool ovr = (relay_ovr_sel() != 0);
        s_relay_form.manual_override = ovr;
        if (ovr) s_relay_form.manual_override_on = (relay_ovr_sel() == 1);
        else s_relay_form.manual_override_on = s_relay_popup_snapshot.manual_override_on;   /* 해제면 방향은 바뀐 것으로 안 침 */
        uint32_t rel = s_relay_timer_snapshot.manual_release_sec;
        if (ovr && s_relay_ovr_rel_dd) {
            uint16_t ri = lv_dropdown_get_selected(s_relay_ovr_rel_dd);
            if (ri < sizeof(s_manual_release_values) / sizeof(s_manual_release_values[0])) rel = s_manual_release_values[ri];
        }
        s_relay_timer_form.manual_release_sec = rel;
    }

    /* 2026-10-03(할 일 AD — 웹 릴레이 팝업) — 위젯에서 선택값만 모으고, 설정 계산은 relay_apply_choices()(웹과 공용)로 */
    ui_web_relay_choices_t c = { 0 };
    c.chan_type = (uint8_t)s_relay_form.chan_type;
    c.y_rises = (lv_dropdown_get_selected(s_relay_direction_word_dd) == 0);   /* 0=도달(Up to) 1=미만(Below) */
    c.z_turns_on = (lv_dropdown_get_selected(s_relay_action_word_dd) == 0);   /* 0=켜짐(On) 1=꺼짐(Off) */
    /* 2026-11-12 — 방식: 미설정이면 타이머·센서 값은 그대로 둠(다시 고를 때 그대로). 설정됨(active) = 미설정이 아님 */
    int mode = relay_mode_sel();
    s_relay_timer_form.timer_mode = (mode == RELAY_MODE_UNSET) ? s_relay_timer_snapshot.timer_mode : (mode == RELAY_MODE_TIMER);
    s_relay_form.active = (mode != RELAY_MODE_UNSET);
    if (!relay_mode_is_sensor(mode)) {
        /* 미설정·타이머 — 숨은 센서 칸 값은 바뀐 것으로 안 침(연 시점 값 그대로, 강제·설정됨만 반영) */
        power_relay_config_t keep = s_relay_popup_snapshot;
        keep.manual_override = s_relay_form.manual_override;
        keep.manual_override_on = s_relay_form.manual_override_on;
        keep.active = s_relay_form.active;
        memcpy(keep.alias, s_relay_form.alias, sizeof(keep.alias));
        s_relay_form = keep;
        return;
    }
    c.center = s_relay_center_value;
    c.margin = s_relay_margin_value;
    c.ai_mode = (mode == RELAY_MODE_SENSOR_AI);
    c.manual_override = s_relay_form.manual_override;
    c.source_kind = (uint8_t)lv_dropdown_get_selected(s_relay_basedon_dd);
    c.group_choice = (uint8_t)lv_dropdown_get_selected(s_relay_group_choice_dd);
    if (s_relay_device_dd_count > 0) {
        uint16_t dev_idx = lv_dropdown_get_selected(s_relay_device_dd);
        if (dev_idx < s_relay_device_dd_count) {
            memcpy(c.device_mac, s_relay_device_dd_macs[dev_idx], 6);
            c.device_valid = true;
        }
    }
    c.stat = (uint8_t)lv_dropdown_get_selected(s_relay_source_stat_dd);
    c.trend_enable = lv_obj_has_state(s_relay_trend_switch, LV_STATE_CHECKED);
    {
        uint16_t ti = lv_dropdown_get_selected(s_relay_trend_window_dd);
        c.trend_samples = (ti < sizeof(s_relay_trend_sample_values) / sizeof(s_relay_trend_sample_values[0]))
                          ? s_relay_trend_sample_values[ti] : 0;
        uint16_t mi = lv_dropdown_get_selected(s_relay_min_hold_dd);
        c.min_hold_sec = (mi < sizeof(s_relay_min_hold_values) / sizeof(s_relay_min_hold_values[0]))
                         ? s_relay_min_hold_values[mi] : 0;
    }
    relay_apply_choices(&s_relay_form, &c);
}

/* 2026-10-03 — 릴레이 팝업 선택값 → 설정(예전 relay_sync_form_from_widgets 뒷부분을 그대로 옮김, 동작 같음).
 * 콘 화면과 웹(UI_WEB_OP_RELAY_APPLY)이 같이 씀 — 계산이 두 갈래로 나뉘지 않게 */
static void relay_apply_choices(power_relay_config_t *f, const ui_web_relay_choices_t *c)
{
    f->chan_type = (sensor_channel_type_t)c->chan_type;
    f->manual_override = c->manual_override;

    /* 문장형 골격: (Z:켜짐/꺼짐) if (채널) (Y:도달/미만) — Y·Z는 각각 독립적으로 그대로
     * 모델에 저장(2026-09-17, "고정/역산 없음" 재설계). direction은 판정루프 전용 파생값으로
     * Y·Z에서 한 번 계산만 함 — 화면 복원은 절대 direction에서 거꾸로 하지 않음 */
    f->y_rises = c->y_rises;
    f->z_turns_on = c->z_turns_on;
    f->direction = (f->z_turns_on == f->y_rises) ? POWER_DIR_ON_ABOVE : POWER_DIR_ON_BELOW;

    /* [값] +/- [오차] -> 방향에 따라 On/Off 임계값으로 환산(2026-09-16 사용자 설계) */
    float center = c->center;
    float margin = fabsf(c->margin);
    if (f->direction == POWER_DIR_ON_ABOVE) {
        f->on_threshold  = center + margin;
        f->off_threshold = center - margin;
    } else {
        f->on_threshold  = center - margin;
        f->off_threshold = center + margin;
    }

    f->ai_mode = c->ai_mode;
    if (f->ai_mode) {
        f->source_kind = POWER_SRC_GROUP_STAT;
        f->group = (f->chan_type == SENSOR_CHAN_TEMP_C) ? POWER_GROUP_AIR : POWER_GROUP_GAS;
        f->stat  = POWER_STAT_AVG;
        if (f->chan_type == SENSOR_CHAN_TEMP_C) {
            /* "정밀 우선" — Fine(SHT45류)이 지금 연결돼 있으면 정밀, 없으면 기본.
             * 2026-09-28 — 예전엔 1주 집계 파일 전체에서 찾았음(stats_agg_collect_macs 제거) — 판정은 실시간이라
             * 지금 연결된 기기로 봄 */
            /* 2026-10-23(센서 중심 구조) — 정밀 공기 온도 센싱이 있으면 정밀(사용자 결정 — 정밀이 있으면 간이는 안 씀) */
            f->precise = stats_precise_exists(SENSOR_CHAN_TEMP_C);
        } else {
            f->precise = false;
        }
        f->trend_enable = true;
        /* trend_sample_count/min_hold_sec은 화면에 없으므로 안 건드림 — 모델의 기존값 유지 */
    } else {
        f->source_kind = (power_source_kind_t)c->source_kind;
        if (f->source_kind == POWER_SRC_GROUP_STAT) {
            if (f->chan_type == SENSOR_CHAN_TEMP_C) {
                uint8_t gc = c->group_choice;  /* 0=Air기본 1=Air정밀 2=Agar */
                f->group = (gc == 2) ? POWER_GROUP_AGAR : POWER_GROUP_AIR;
                f->precise = (gc == 1);
            } else {
                f->group = POWER_GROUP_GAS;
                f->precise = false;
            }
        } else if (c->device_valid) {
            {
                memcpy(f->device_mac, c->device_mac, 6);
                /* 2026-09-18(발견 — 롤러 범위를 Fine/Basic 센서 스펙 기준으로 정하려면
                 * precise가 항상 정확해야 하는데, Device 소스일 땐 여태 안 채워지고 있었음 */
                bool is_precise = false;
                stats_classify(f->device_mac, (uint8_t)f->chan_type, NULL, &is_precise);
                f->precise = is_precise;
            }
        }
        f->stat = (power_source_stat_t)c->stat;
        f->trend_enable = c->trend_enable;
        /* 2026-09-18: 텍스트입력 대신 프리셋 드랍다운 — 값이 선택지에 있을 때만 반영(0 = 선택지 밖) */
        if (c->trend_samples) f->trend_sample_count = c->trend_samples;
        if (c->min_hold_sec) f->min_hold_sec = c->min_hold_sec;
    }
}

/* 2026-09-18(사용자 지시 — "값을 사용자가 이미 지정했는데... 최대 값을 넘으면 강제로
 * 낮추면서 사용자에게 알려야") — Fine/Basic(정밀/기본) 전환 등으로 롤러 유효범위가
 * 줄어들면(예: SHT45 125도 -> SCD41 60도) 기존 지정값이 범위를 벗어날 수 있음. 매 dirty체크
 * 때마다 현재 채널·precise 기준 범위로 clamp하고, 실제로 바뀌었으면 토스트로 알림 */
static bool relay_clamp_center_margin_to_spec(void)
{
    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    if (chan_idx >= sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) chan_idx = 0;
    relay_roller_spec_t spec = relay_roller_spec_for_channel(s_relay_chan_type_values[chan_idx], s_relay_form.precise);
    bool clamped = false;
    if (s_relay_center_value > spec.max_v) { s_relay_center_value = spec.max_v; clamped = true; }
    if (s_relay_center_value < spec.min_v) { s_relay_center_value = spec.min_v; clamped = true; }
    float margin_max = relay_margin_max_for_channel(s_relay_chan_type_values[chan_idx], s_relay_form.precise);
    if (s_relay_margin_value > margin_max) { s_relay_margin_value = margin_max; clamped = true; }
    if (clamped) {
        relay_update_units();
        show_toast(ui_str(STR_MSG_RELAY_VALUE_CLAMPED), lv_palette_main(LV_PALETTE_ORANGE));
    }
    return clamped;
}

/* dirty = 모델을 방금 값으로 다시 채운 뒤 스냅샷(팝업 연 시점)과 실제로 다른가 — "이벤트가
 * 떴는가"가 아니라 "값이 정말 다른가"로 판정(2026-09-17, 근본원인 재조사 후 재설계) */
static void cb_relay_field_dirty(lv_event_t *e)
{
    (void)e;
    relay_sync_form_from_widgets();  /* precise를 먼저 최신화 */
    if (relay_clamp_center_margin_to_spec()) {
        /* clamp로 center/margin이 바뀌었으면 on/off_threshold도 그 새 값 기준으로 재계산 */
        relay_sync_form_from_widgets();
    }
    if (!s_relay_apply_btn) return;
    bool dirty = (memcmp(&s_relay_form, &s_relay_popup_snapshot, sizeof(s_relay_form)) != 0) ||
                 (memcmp(&s_relay_timer_form, &s_relay_timer_snapshot, sizeof(s_relay_timer_form)) != 0);   /* 2026-10-09 */
    /* 2026-11-12(2-2) — 센서 방식인데 채널을 아직 안 골랐으면 적용 안 됨 */
    if (relay_mode_is_sensor(relay_mode_sel()) && !s_relay_chan_chosen) dirty = false;
    if (dirty) lv_obj_remove_state(s_relay_apply_btn, LV_STATE_DISABLED);
    else lv_obj_add_state(s_relay_apply_btn, LV_STATE_DISABLED);
}

/* 2026-10-09(사용자 설계) — 방식 드롭다운. 예전의 "AI를 켜면 강제가 꺼짐"(AI/수동 상호배타)은 없앰 — 강제는 방식 위의
 * 별개 단계(강제를 풀면 고른 방식대로) */
static void cb_relay_mode_changed(lv_event_t *e)
{
    relay_apply_row_visibility();
    cb_relay_field_dirty(e);
}

/* 2026-11-12 — 강제 칸(해제/켬/끔): 자동 해제 칸 켜고 끄기 + dirty */
static void cb_relay_ovr_changed(lv_event_t *e)
{
    relay_apply_row_visibility();
    cb_relay_field_dirty(e);
}

static void cb_relay_basedon_changed(lv_event_t *e)
{
    relay_apply_row_visibility();
    cb_relay_field_dirty(e);
}

static void cb_relay_chan_changed(lv_event_t *e)
{
    /* 2026-09-17(사용자 지시 — "사용자가 지정한 적이 없으면 디폴트가 뜨는 거지") — 이
     * 릴레이는 지금까지 다른 채널 기준으로 값이 저장돼 있었을 수 있어서(예: 온도 20), 채널을
     * 바꾸면 그 값은 새 채널 기준으로 의미가 없음 — 새 채널의 디폴트 중심/오차로 갱신 */
    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    if (chan_idx < sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) {
        relay_default_center_margin_for_channel(s_relay_chan_type_values[chan_idx],
                                                  &s_relay_center_value, &s_relay_margin_value);
    }
    if (!s_relay_chan_chosen) {   /* 2026-11-12(2-2) — 처음 고름: "선택" 문구를 걷고 값 칸을 채움 */
        s_relay_chan_chosen = true;
        lv_dropdown_set_text(s_relay_chan_dd, NULL);
    }
    relay_apply_row_visibility();
    relay_rebuild_device_dropdown();
    relay_update_units();
    cb_relay_field_dirty(e);
}

static void cb_relay_trend_switch_changed(lv_event_t *e)
{
    bool on = lv_obj_has_state(s_relay_trend_switch, LV_STATE_CHECKED);
    if (on) lv_obj_remove_state(s_relay_trend_window_dd, LV_STATE_DISABLED);
    else lv_obj_add_state(s_relay_trend_window_dd, LV_STATE_DISABLED);
    cb_relay_field_dirty(e);
}

/* 2026-09-17(사용자 재보고 — "또 다시 롤러 팝업 안뜨기 시작했다. 입력을 못받는 문제만이
 * 아니었나봐") — 근본원인: Cancel 버튼이 범용 cb_modal_close()에 바로 연결돼 있었는데, 그
 * 함수는 s_value_roller를 모름/안 지움. 그래서 Cancel을 한 번이라도 누르면 s_value_roller가
 * 이미 삭제된(dangling) 위젯을 계속 가리키게 되고, open_value_roller_popup()의
 * "if (s_value_roller) return;" 가드가 그 뒤로 영원히 팝업 열기를 막아버림 — 탭 영역을
 * 넓힌 앞선 수정과는 독립된 별개 버그였음. Cancel 전용 콜백으로 분리해서 확실히 리셋 */
static void cb_value_roller_cancel(lv_event_t *e)
{
    s_value_roller = NULL;
    s_value_roller2 = NULL;
    s_value_roller3 = NULL;
    cb_modal_close(e);
}

static void cb_value_roller_confirm(lv_event_t *e)
{
    if (s_value_roller) {
        float value;
        if (s_value_roller3) {
            /* CO2: 천/백/십의 자리 3-롤러, 일의 자리는 항상 고정 0 */
            int thousands = (int)lv_roller_get_selected(s_value_roller);
            int hundreds  = (int)lv_roller_get_selected(s_value_roller2);
            int tens      = (int)lv_roller_get_selected(s_value_roller3);
            value = (float)(thousands * 1000 + hundreds * 100 + tens * 10);
        } else if (s_value_roller2) {
            /* 정수부(부호 포함) + 소수 첫째자리 2-롤러 조합 — 소수는 정수부의 부호 방향으로
             * 더함(정수부가 정확히 0일 때는 양의 방향으로 취급) */
            int whole = s_value_roller_r1_min + (int)lv_roller_get_selected(s_value_roller);
            int frac = (int)lv_roller_get_selected(s_value_roller2);
            value = (whole >= 0) ? ((float)whole + (float)frac / 10.0f)
                                  : ((float)whole - (float)frac / 10.0f);
        } else {
            uint16_t sel = lv_roller_get_selected(s_value_roller);
            value = s_value_roller_min + (float)sel * s_value_roller_step;
        }
        /* 2026-09-18 — CO2 3-롤러는 자리마다 독립이라 조합 결과가 spec 범위(예: 400~5000)를
         * 벗어날 수 있음(예: 0-0-0=0) — 확정 값을 실제 유효범위로 clamp */
        if (value < s_value_roller_min) value = s_value_roller_min;
        if (value > s_value_roller_max) value = s_value_roller_max;
        if (s_value_roller_target_var) *s_value_roller_target_var = value;
        if (s_value_roller_target_lbl) {
            char buf[16];
            relay_format_value(buf, sizeof(buf), value, s_value_roller_decimals);
            lv_label_set_text(s_value_roller_target_lbl, buf);
        }
        cb_relay_field_dirty(e);
    }
    s_value_roller = NULL;
    s_value_roller2 = NULL;
    s_value_roller3 = NULL;
    cb_modal_close(e);
}

/* is_margin(2026-09-17, 사용자 질문 — "오차 -값은 뭐야?") — 오차(마진)는 Apply 시 항상
 * fabsf()로 절대값만 씀(cb_relay_apply_clicked), 즉 음수를 고를 수 있어도 의미가 없어서
 * 사용자가 지적한 그대로 "혼란만 주는 죽은 선택지"였음. 중심값(Center)과 같은 표(부호 포함
 * 전체 범위)를 그대로 재사용한 게 원인 — 오차 롤러만 최소값을 0으로 고정해서 애초에 음수를
 * 고를 수 없게 함(최대값/간격/소수자리는 채널과 동일하게 유지) */
static void open_value_roller_popup(lv_obj_t *target_lbl, float *target_var, bool is_margin)
{
    if (s_value_roller) return;
    uint16_t chan_idx = lv_dropdown_get_selected(s_relay_chan_dd);
    if (chan_idx >= sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0])) chan_idx = 0;
    /* 2026-09-18 — 모델을 먼저 최신화해서 현재 Fine/Basic 선택이 반영된 s_relay_form.precise를
     * 씀(롤러 상한이 센서 스펙에 따라 달라짐) */
    relay_sync_form_from_widgets();
    relay_roller_spec_t spec = relay_roller_spec_for_channel(s_relay_chan_type_values[chan_idx], s_relay_form.precise);
    if (is_margin) {
        spec.min_v = 0.0f;
        spec.max_v = relay_margin_max_for_channel(s_relay_chan_type_values[chan_idx], s_relay_form.precise);  /* 10-03 */
    }

    s_value_roller_target_lbl = target_lbl;
    s_value_roller_target_var = target_var;
    s_value_roller_min = spec.min_v;
    s_value_roller_max = spec.max_v;
    s_value_roller_step = spec.step;
    s_value_roller_decimals = spec.decimals;

    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_SETTING, MODAL_KIND_NORMAL);

    if (spec.decimals > 0) {
        /* 2026-09-17(사용자 설계 — "폰처럼 반응이 빠르지 않아서... 온도는 2개(정수, 소수
         * 이하)로") — 정수부(부호 포함) + 소수 첫째자리(0-9) 롤러 2개로 분할. 항목 701개짜리
         * 단일 롤러보다 각각 훨씬 짧아 스크롤 부담이 줄고, 음수 쪽(정수부 롤러 앞머리)에도
         * 쉽게 닿는다 */
        lv_obj_t *roller_row = lv_obj_create(box);
        lv_obj_set_size(roller_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(roller_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(roller_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(roller_row, 0, 0);
        lv_obj_set_style_pad_all(roller_row, 0, 0);
        lv_obj_set_style_pad_column(roller_row, 8, 0);

        int r1_min = (int)spec.min_v;
        int r1_max = (int)spec.max_v;
        int r1_count = r1_max - r1_min + 1;
        s_value_roller_r1_min = r1_min;
        size_t cap1 = (size_t)r1_count * 6 + 8;
        char *opts1 = heap_caps_malloc(cap1, MALLOC_CAP_SPIRAM);
        if (opts1) {
            opts1[0] = '\0';
            for (int i = 0; i < r1_count; i++) {
                char line[8];
                snprintf(line, sizeof(line), "%d", r1_min + i);
                if (i > 0) strncat(opts1, "\n", cap1 - strlen(opts1) - 1);
                strncat(opts1, line, cap1 - strlen(opts1) - 1);
            }
        }
        s_value_roller = lv_roller_create(roller_row);
        lv_obj_set_flex_grow(s_value_roller, 1);
        lv_obj_set_style_text_font(s_value_roller, ui_font_get(UI_FONT_SIZE_18), 0);
        if (opts1) { lv_roller_set_options(s_value_roller, opts1, LV_ROLLER_MODE_NORMAL); heap_caps_free(opts1); }

        int whole = (int)*target_var;  /* 0방향 절단 — 온도/습도 범위 내에서 충분 */
        int r1_sel = whole - r1_min;
        if (r1_sel < 0) r1_sel = 0;
        if (r1_sel >= r1_count) r1_sel = r1_count - 1;
        lv_roller_set_selected(s_value_roller, (uint16_t)r1_sel, LV_ANIM_OFF);

        /* 2026-09-17(사용자 지시 — "롤러 사이에 .을 찍어서 구분") — 정수부/소수부 롤러
         * 두 개가 그냥 나란히 있으면 뭘 뜻하는지 안 보여서, 소수점을 그대로 사이에 찍음 */
        lv_obj_t *dot_lbl = lv_label_create(roller_row);
        lv_label_set_text(dot_lbl, ".");
        lv_obj_set_style_text_font(dot_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

        char opts2[24] = "0\n1\n2\n3\n4\n5\n6\n7\n8\n9";
        s_value_roller2 = lv_roller_create(roller_row);
        lv_obj_set_flex_grow(s_value_roller2, 1);
        lv_obj_set_style_text_font(s_value_roller2, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_roller_set_options(s_value_roller2, opts2, LV_ROLLER_MODE_NORMAL);
        int r2_sel = (int)(fabsf(*target_var - (float)whole) * 10.0f + 0.5f);
        if (r2_sel > 9) r2_sel = 9;
        if (r2_sel < 0) r2_sel = 0;
        lv_roller_set_selected(s_value_roller2, (uint16_t)r2_sel, LV_ANIM_OFF);

        lv_obj_t *unit_lbl = lv_label_create(roller_row);
        lv_label_set_text(unit_lbl, ui_str(s_relay_unit_values[chan_idx]));
        lv_obj_set_style_text_font(unit_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    } else {
        /* 2026-09-17(사용자 설계 — "이산화탄소는 네자리인데 단단위까지 설정할 필요는 없어서
         * 롤러 3개(천/백/십의 자리) + '0 ppm' 형태... 오차는 같은 구조 재사용(옵션B),
         * 천자리 초기값은 실제 값에서 자연히 계산") — 일의 자리는 항상 고정 "0"(step=10과
         * 일치), Center/Margin 모두 이 3-롤러 구조 공용 */
        lv_obj_t *roller_row = lv_obj_create(box);
        lv_obj_set_size(roller_row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(roller_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(roller_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(roller_row, 0, 0);
        lv_obj_set_style_pad_all(roller_row, 0, 0);
        lv_obj_set_style_pad_column(roller_row, 8, 0);

        int total = (int)(*target_var + 0.5f);
        if (total < 0) total = 0;
        int max_thousands = (int)(spec.max_v / 1000.0f + 0.5f);
        int thousands = total / 1000;
        int hundreds  = (total / 100) % 10;
        int tens      = (total / 10) % 10;
        if (thousands > max_thousands) thousands = max_thousands;

        char opts_th[24];
        opts_th[0] = '\0';
        for (int i = 0; i <= max_thousands; i++) {
            char line[12];
            snprintf(line, sizeof(line), "%d", i);
            if (i > 0) strncat(opts_th, "\n", sizeof(opts_th) - strlen(opts_th) - 1);
            strncat(opts_th, line, sizeof(opts_th) - strlen(opts_th) - 1);
        }
        s_value_roller = lv_roller_create(roller_row);
        lv_obj_set_flex_grow(s_value_roller, 1);
        lv_obj_set_style_text_font(s_value_roller, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_roller_set_options(s_value_roller, opts_th, LV_ROLLER_MODE_NORMAL);
        lv_roller_set_selected(s_value_roller, (uint16_t)thousands, LV_ANIM_OFF);

        const char *opts_09 = "0\n1\n2\n3\n4\n5\n6\n7\n8\n9";
        s_value_roller2 = lv_roller_create(roller_row);
        lv_obj_set_flex_grow(s_value_roller2, 1);
        lv_obj_set_style_text_font(s_value_roller2, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_roller_set_options(s_value_roller2, opts_09, LV_ROLLER_MODE_NORMAL);
        lv_roller_set_selected(s_value_roller2, (uint16_t)hundreds, LV_ANIM_OFF);

        s_value_roller3 = lv_roller_create(roller_row);
        lv_obj_set_flex_grow(s_value_roller3, 1);
        lv_obj_set_style_text_font(s_value_roller3, ui_font_get(UI_FONT_SIZE_18), 0);
        lv_roller_set_options(s_value_roller3, opts_09, LV_ROLLER_MODE_NORMAL);
        lv_roller_set_selected(s_value_roller3, (uint16_t)tens, LV_ANIM_OFF);

        lv_obj_t *fixed0_lbl = lv_label_create(roller_row);
        lv_label_set_text(fixed0_lbl, "0");
        lv_obj_set_style_text_font(fixed0_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

        lv_obj_t *unit_lbl = lv_label_create(roller_row);
        lv_label_set_text(unit_lbl, ui_str(s_relay_unit_values[chan_idx]));
        lv_obj_set_style_text_font(unit_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    }

    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_value_roller_cancel, NULL);
    add_modal_button(btn_row, STR_BTN_CONFIRM, cb_value_roller_confirm, NULL);
}

static void cb_relay_value_tap(lv_event_t *e)
{
    (void)e;
    if (!s_relay_chan_chosen) return;   /* 2026-11-12(2-2) — 채널을 먼저 고름 */
    open_value_roller_popup(s_relay_value_lbl, &s_relay_center_value, false);
}

static void cb_relay_margin_tap(lv_event_t *e)
{
    (void)e;
    if (!s_relay_chan_chosen) return;
    open_value_roller_popup(s_relay_margin_lbl, &s_relay_margin_value, true);
}

/* 나머지 필드는 전부 이 버튼 하나로 한꺼번에 저장(2026-09-16 — 서로 의존적인 값들이라
 * 필드별 개별 Apply보다 단순). AI On이면 상세항목은 화면에 없으므로 안 읽고 스마트
 * 기본값으로 채움(사용자 설계 대화: "정밀 우선", "추세 On", "평균") */
static void cb_relay_apply_clicked(lv_event_t *e)
{
    (void)e;
    if (s_relay_popup_idx < 0) return;
    /* 모델(s_relay_form)이 항상 화면과 동기화돼 있으므로(모든 콘트롤이 cb_relay_field_dirty
     * 경유로 relay_sync_form_from_widgets() 호출) 여기서 다시 위젯을 읽지 않고 모델을 그대로
     * 저장 — "위젯에서 다시 읽기"와 "모델에 쓰기"가 두 갈래로 나뉘어 있던 게 이전 버그의
     * 구조적 원인이었음(2026-09-17) */
    relay_sync_form_from_widgets();  /* 혹시 아직 dirty체크를 안 거친 마지막 위젯 변경 반영 */
    /* 본 설정 Apply만 true로 세팅(2026-09-16 실기 크래시 수정). 2026-10-09 — 센서 방식으로 적용할 때만(강제·타이머로 적용하면서
     * 아직 안 정한 센서 기본값이 "설정됨"이 되지 않게) */
    int mode = relay_mode_sel();
    if (relay_mode_is_sensor(mode)) {
        if (!s_relay_chan_chosen) return;   /* 2026-11-12(2-2) — 버튼이 꺼져 있어 안 오지만 방어 */
        s_relay_form.configured = true;
    }
    power_relay_set_timer(s_relay_popup_idx, &s_relay_timer_form);   /* 2026-10-09 — 타이머 먼저(아래 set_config가 바로 다시 판정) */
    /* 2026-11-12 — 자동 해제 시각은 강제를 새로 걸거나 켬/끔·자동 해제를 바꿨을 때만 다시 잼(방식만 바꿨을 때 남은 시간 유지).
     * 강제 해제면 set_config가 예약을 지움 */
    if (s_relay_form.manual_override &&
        (!s_relay_popup_snapshot.manual_override || s_relay_form.manual_override_on != s_relay_popup_snapshot.manual_override_on ||
         s_relay_timer_form.manual_release_sec != s_relay_timer_snapshot.manual_release_sec)) {
        power_relay_set_manual_release(s_relay_popup_idx, s_relay_timer_form.manual_release_sec);
    }
    power_relay_set_config(s_relay_popup_idx, &s_relay_form);
    /* 2026-09-17(사용자 정정 — "적용하고 팝업을 닫아는, 적용 후 사람이 닫는단 말이었어") —
     * 프로젝트 컨벤션(plain dismiss=우측상단 X, 액션 버튼=Apply 등, 절대 안 섞음)대로
     * Apply는 저장만 하고 팝업은 안 닫음. 스냅샷을 방금 저장한 모델로 갱신해서 dirty=false로
     * 만들고 버튼을 다시 비활성화하는 것 자체가 "적용됨" 피드백 */
    s_relay_popup_snapshot = s_relay_form;
    s_relay_timer_snapshot = s_relay_timer_form;   /* 2026-10-09 */
    lv_obj_add_state(s_relay_apply_btn, LV_STATE_DISABLED);
}

static void teardown_relay_popup(void)
{
    if (!s_relay_popup) return;
    if (s_relay_keyboard) { lv_obj_delete(s_relay_keyboard); s_relay_keyboard = NULL; }
    lv_obj_delete(s_relay_popup);
    s_relay_popup = NULL;
    s_relay_popup_title = NULL;
    s_relay_alias_ta = NULL;
    s_relay_alias_apply_btn = NULL;
    s_relay_ai_switch = NULL;
    s_relay_gray_panel = NULL;
    s_relay_action_word_dd = NULL;
    s_relay_chan_dd = NULL;
    s_relay_direction_word_dd = NULL;
    s_relay_value_lbl = NULL;
    s_relay_margin_lbl = NULL;
    s_relay_unit_lbl = NULL;
    s_relay_advanced_box = NULL;
    s_relay_basedon_dd = NULL;
    s_relay_group_choice_dd = NULL;
    s_relay_device_dd = NULL;
    s_relay_source_stat_dd = NULL;
    s_relay_min_hold_dd = NULL;
    s_relay_trend_switch = NULL;
    s_relay_trend_window_dd = NULL;
    s_relay_apply_btn = NULL;
    s_relay_apply_lbl = NULL;
    s_relay_act_item_row = s_relay_item_group = s_relay_sentence_row = s_relay_timer_box = s_relay_mode_dd = NULL;   /* 2026-10-09 */
    s_relay_override_box = s_relay_ovr_dd = s_relay_ovr_rel_dd = NULL;
    s_rt_on_name = s_rt_off_name = s_rt_on_lbl = s_rt_off_lbl = NULL;
    s_rt_dn_switch = s_rt_dn_box = s_rt_daystart_lbl = s_rt_nightstart_lbl = s_rt_non_lbl = s_rt_noff_lbl = NULL;
    s_relay_popup_idx = -1;
}

static void cb_close_relay_popup(lv_event_t *e)
{
    (void)e;
    teardown_relay_popup();
}

/* 2026-09-16(사용자 지시 — "설정이 한 화면을 넘어가는데, 두 줄로 만들 수 있을까?") — 필드
 * 하나당 한 줄이던 걸 두 개씩 한 줄에 배치. relay_make_pair_row()가 좌우 절반씩 나눠먹는
 * 가로줄을 만들고, 그 안에 relay_field_group()으로 [라벨+컨트롤] 묶음을 하나씩 넣음 */
static lv_obj_t *relay_make_pair_row(lv_obj_t *parent)
{
    lv_obj_t *row = lv_obj_create(parent);
    lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_bg_opa(row, LV_OPA_TRANSP, 0);  /* 2026-09-17 — 회색판넬 배경이 비치게 */
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_style_pad_column(row, 16, 0);
    return row;
}

static lv_obj_t *relay_field_group(lv_obj_t *pair_row, ui_str_id_t label_id)
{
    lv_obj_t *group = lv_obj_create(pair_row);
    lv_obj_set_flex_grow(group, 1);
    lv_obj_set_height(group, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(group, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(group, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(group, 0, 0);
    lv_obj_set_style_bg_opa(group, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(group, 0, 0);

    lv_obj_t *lbl = lv_label_create(group);
    lv_label_set_text(lbl, ui_str(label_id));
    lv_obj_set_style_text_font(lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    return group;
}

static lv_obj_t *relay_popup_dropdown_field(lv_obj_t *pair_row, ui_str_id_t label_id, const char *options,
                                              lv_event_cb_t changed_cb)
{
    lv_obj_t *group = relay_field_group(pair_row, label_id);
    lv_obj_t *dd = lv_dropdown_create(group);
    lv_obj_set_style_pad_ver(dd, 7, 0);
    lv_dropdown_set_options(dd, options);
    lv_obj_set_style_text_font(dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(dd, options);
    if (changed_cb) lv_obj_add_event_cb(dd, changed_cb, LV_EVENT_VALUE_CHANGED, NULL);
    return dd;
}

/* ── 2026-10-09 릴레이 타이머 칸(할 일 AG — 사용자 설계) ──
 * 켜기·끄기 시간(시·분·초), 낮·밤 구분 스위치, 구분하면 낮 시작·밤 시작(HH:MM)과 밤 켜기·끄기. 시간 칸은 탭하면 롤러 창 */
enum { RT_ON = 0, RT_OFF, RT_DAYSTART, RT_NIGHTSTART, RT_NON, RT_NOFF };
static lv_obj_t *s_tr_h = NULL, *s_tr_m = NULL, *s_tr_s = NULL;
static int s_tr_field = -1;

static void relay_timer_refresh_labels(void)
{
    if (!s_relay_timer_box) return;
    char b[24];
    const power_relay_timer_t *t = &s_relay_timer_form;
    fmt_duration(b, sizeof(b), t->on_sec);          lv_label_set_text(s_rt_on_lbl, b);
    fmt_duration(b, sizeof(b), t->off_sec);         lv_label_set_text(s_rt_off_lbl, b);
    fmt_duration(b, sizeof(b), t->night_on_sec);    lv_label_set_text(s_rt_non_lbl, b);
    fmt_duration(b, sizeof(b), t->night_off_sec);   lv_label_set_text(s_rt_noff_lbl, b);
    fmt_clock_min(b, sizeof(b), t->day_start_min);  lv_label_set_text(s_rt_daystart_lbl, b);
    fmt_clock_min(b, sizeof(b), t->night_start_min); lv_label_set_text(s_rt_nightstart_lbl, b);
    lv_label_set_text(s_rt_on_name, ui_str(t->day_night ? STR_LABEL_DAY_ON : STR_LABEL_TIMER_ON));
    lv_label_set_text(s_rt_off_name, ui_str(t->day_night ? STR_LABEL_DAY_OFF : STR_LABEL_TIMER_OFF));
    if (t->day_night) lv_obj_remove_flag(s_rt_dn_box, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_rt_dn_box, LV_OBJ_FLAG_HIDDEN);
}

static void cb_time_roller_close(lv_event_t *e)
{
    s_tr_h = s_tr_m = s_tr_s = NULL;
    s_tr_field = -1;
    cb_modal_close(e);
}

static void cb_time_roller_confirm(lv_event_t *e)
{
    if (s_tr_h && s_tr_m && s_tr_field >= 0) {
        uint32_t h = lv_roller_get_selected(s_tr_h), m = lv_roller_get_selected(s_tr_m);
        uint32_t s = s_tr_s ? lv_roller_get_selected(s_tr_s) : 0;
        power_relay_timer_t *t = &s_relay_timer_form;
        uint32_t dur = h * 3600 + m * 60 + s;
        switch (s_tr_field) {
            case RT_ON:         t->on_sec = dur; break;
            case RT_OFF:        t->off_sec = dur; break;
            case RT_NON:        t->night_on_sec = dur; break;
            case RT_NOFF:       t->night_off_sec = dur; break;
            case RT_DAYSTART:   t->day_start_min = (uint16_t)(h * 60 + m); break;
            case RT_NIGHTSTART: t->night_start_min = (uint16_t)(h * 60 + m); break;
        }
        relay_timer_refresh_labels();
        cb_relay_field_dirty(e);
    }
    cb_time_roller_close(e);
}

static lv_obj_t *time_roller(lv_obj_t *row, int count, int sel)
{
    char *opts = heap_caps_malloc((size_t)count * 4 + 4, MALLOC_CAP_SPIRAM);   /* "00\n".."59" — 스택에 안 둠 */
    lv_obj_t *r = lv_roller_create(row);
    lv_obj_set_flex_grow(r, 1);
    lv_obj_set_style_text_font(r, ui_font_get(UI_FONT_SIZE_18), 0);
    if (opts) {
        size_t n = 0;
        for (int i = 0; i < count; i++) n += (size_t)sprintf(opts + n, i ? "\n%02d" : "%02d", i);
        lv_roller_set_options(r, opts, LV_ROLLER_MODE_NORMAL);
        heap_caps_free(opts);
    }
    if (sel >= count) sel = count - 1;
    lv_roller_set_selected(r, (uint16_t)(sel < 0 ? 0 : sel), LV_ANIM_OFF);
    lv_obj_set_width(r, 70);
    return r;
}

static void time_roller_unit(lv_obj_t *row, int unit_line)
{
    const char *u = ui_str(STR_DUR_UNITS);
    for (int i = 0; i < unit_line && u; i++) { u = strchr(u, '\n'); if (u) u++; }
    char b[16] = "";
    if (u) { const char *e = strchr(u, '\n'); snprintf(b, sizeof(b), "%.*s", e ? (int)(e - u) : (int)strlen(u), u); }
    lv_obj_t *l = lv_label_create(row);
    lv_label_set_text(l, b);
    lv_obj_set_style_text_font(l, ui_font_get(UI_FONT_SIZE_18), 0);
}

static void cb_rt_tap(lv_event_t *e)
{
    if (s_tr_h) return;
    int field = (int)(intptr_t)lv_event_get_user_data(e);
    const power_relay_timer_t *t = &s_relay_timer_form;
    bool clock = (field == RT_DAYSTART || field == RT_NIGHTSTART);
    uint32_t v = 0;
    switch (field) {
        case RT_ON: v = t->on_sec; break;
        case RT_OFF: v = t->off_sec; break;
        case RT_NON: v = t->night_on_sec; break;
        case RT_NOFF: v = t->night_off_sec; break;
        case RT_DAYSTART: v = (uint32_t)t->day_start_min * 60; break;
        case RT_NIGHTSTART: v = (uint32_t)t->night_start_min * 60; break;
    }
    s_tr_field = field;
    lv_obj_t *box = create_modal();
    create_modal_title(box, STR_TITLE_SETTING, MODAL_KIND_NORMAL);
    lv_obj_t *row = lv_obj_create(box);
    lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(row, 0, 0);
    lv_obj_set_style_pad_all(row, 0, 0);
    lv_obj_set_style_pad_column(row, 6, 0);
    s_tr_h = time_roller(row, 24, (int)(v / 3600));
    if (clock) { lv_obj_t *c = lv_label_create(row); lv_label_set_text(c, ":"); lv_obj_set_style_text_font(c, ui_font_get(UI_FONT_SIZE_18), 0); }
    else time_roller_unit(row, 0);
    s_tr_m = time_roller(row, 60, (int)((v / 60) % 60));
    if (!clock) {
        time_roller_unit(row, 1);
        s_tr_s = time_roller(row, 60, (int)(v % 60));
        time_roller_unit(row, 2);
    } else {
        s_tr_s = NULL;
    }
    lv_obj_t *btn_row = create_modal_btn_row(box);
    add_modal_button(btn_row, STR_BTN_CANCEL, cb_time_roller_close, NULL);
    add_modal_button(btn_row, STR_BTN_CONFIRM, cb_time_roller_confirm, NULL);
}

static void cb_rt_dn_changed(lv_event_t *e)
{
    s_relay_timer_form.day_night = lv_obj_has_state(s_rt_dn_switch, LV_STATE_CHECKED);
    relay_timer_refresh_labels();
    cb_relay_field_dirty(e);
}

static lv_obj_t *rt_value_label(lv_obj_t *group, int field)
{
    lv_obj_t *l = lv_label_create(group);
    lv_obj_set_style_text_font(l, ui_font_get(UI_FONT_SIZE_18), 0);
    style_inverted_control(l);
    lv_obj_add_flag(l, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(l, cb_rt_tap, LV_EVENT_CLICKED, (void *)(intptr_t)field);
    return l;
}

static void relay_build_timer_box(lv_obj_t *parent)
{
    s_relay_timer_box = lv_obj_create(parent);
    lv_obj_set_size(s_relay_timer_box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_relay_timer_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_relay_timer_box, 0, 0);
    lv_obj_set_style_bg_opa(s_relay_timer_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_relay_timer_box, 0, 0);
    lv_obj_set_style_pad_row(s_relay_timer_box, 10, 0);

    lv_obj_t *r1 = relay_make_pair_row(s_relay_timer_box);
    lv_obj_t *g_on = relay_field_group(r1, STR_LABEL_TIMER_ON);
    s_rt_on_name = lv_obj_get_child(g_on, 0);
    s_rt_on_lbl = rt_value_label(g_on, RT_ON);
    lv_obj_t *g_off = relay_field_group(r1, STR_LABEL_TIMER_OFF);
    s_rt_off_name = lv_obj_get_child(g_off, 0);
    s_rt_off_lbl = rt_value_label(g_off, RT_OFF);

    lv_obj_t *r2 = relay_make_pair_row(s_relay_timer_box);
    lv_obj_t *g_dn = relay_field_group(r2, STR_LABEL_DAY_NIGHT);
    s_rt_dn_switch = lv_switch_create(g_dn);
    if (s_relay_timer_form.day_night) lv_obj_add_state(s_rt_dn_switch, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_rt_dn_switch, cb_rt_dn_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_t *sp = lv_obj_create(r2);   /* 오른쪽 절반 비움(두 칸 배치 유지) */
    lv_obj_set_flex_grow(sp, 1);
    lv_obj_set_height(sp, LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(sp, 0, 0);
    lv_obj_set_style_bg_opa(sp, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(sp, 0, 0);

    s_rt_dn_box = lv_obj_create(s_relay_timer_box);
    lv_obj_set_size(s_rt_dn_box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_rt_dn_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_rt_dn_box, 0, 0);
    lv_obj_set_style_bg_opa(s_rt_dn_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_rt_dn_box, 0, 0);
    lv_obj_set_style_pad_row(s_rt_dn_box, 10, 0);
    lv_obj_t *r3 = relay_make_pair_row(s_rt_dn_box);
    s_rt_daystart_lbl = rt_value_label(relay_field_group(r3, STR_LABEL_DAY_START), RT_DAYSTART);
    s_rt_nightstart_lbl = rt_value_label(relay_field_group(r3, STR_LABEL_NIGHT_START), RT_NIGHTSTART);
    lv_obj_t *r4 = relay_make_pair_row(s_rt_dn_box);
    s_rt_non_lbl = rt_value_label(relay_field_group(r4, STR_LABEL_NIGHT_ON), RT_NON);
    s_rt_noff_lbl = rt_value_label(relay_field_group(r4, STR_LABEL_NIGHT_OFF), RT_NOFF);

    relay_timer_refresh_labels();
}

/* 2026-10-09(사용자 설계) — 방식 = 강제: 켬/끔과 자동 해제(적용을 눌러야 반영 — 예전 경고 창은 없앰) */
static void relay_build_override_box(lv_obj_t *parent, const power_relay_config_t *cfg)
{
    s_relay_override_box = lv_obj_create(parent);
    lv_obj_set_size(s_relay_override_box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_relay_override_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_relay_override_box, 0, 0);
    lv_obj_set_style_bg_opa(s_relay_override_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_relay_override_box, 0, 0);
    lv_obj_t *r = relay_make_pair_row(s_relay_override_box);
    /* 2026-11-12 — 강제: 해제 / 켬 / 끔(방식과 따로, 늘 보임). 자동 해제는 강제일 때만 고름 */
    s_relay_ovr_dd = relay_popup_dropdown_field(r, STR_LABEL_MANUAL_MODE, ui_str(STR_OPT_OVERRIDE_LIST), cb_relay_ovr_changed);
    lv_dropdown_set_selected(s_relay_ovr_dd, !cfg->manual_override ? 0 : (cfg->manual_override_on ? 1 : 2));
    s_relay_ovr_rel_dd = relay_popup_dropdown_field(r, STR_LABEL_MANUAL_RELEASE, ui_str(STR_OPT_MANUAL_RELEASE_LIST), cb_relay_field_dirty);
    int ri = find_value_index(s_manual_release_values, sizeof(s_manual_release_values) / sizeof(s_manual_release_values[0]),
                              cfg->manual_override ? s_relay_timer_form.manual_release_sec : 0);
    lv_dropdown_set_selected(s_relay_ovr_rel_dd, (uint16_t)(ri >= 0 ? ri : 0));
}

/* 2026-10-18 — 별명이 없을 때 이름: 보드 릴레이 "릴레이 N", 원격릴레이 "원격릴레이" */
static void relay_default_name(int idx, char *out, size_t cap)
{
    if (power_relay_is_remote(idx)) snprintf(out, cap, ui_str(STR_RELAY_REMOTE_NAME_FMT), idx - POWER_RELAY_REMOTE_FIRST + 1);   /* 11-18 — 원격 여러 대 */
    else snprintf(out, cap, ui_str(STR_RELAY_DEFAULT_NAME_FMT), idx + 1);
}

static void cb_relay_remote_failsafe_changed(lv_event_t *e)
{
    static const uint16_t s_min[] = { 1, 10, 30, 60 };   /* STR_OPT_REMOTE_FAILSAFE_LIST 순서 */
    uint32_t sel = lv_dropdown_get_selected(lv_event_get_target(e));
    if (sel < 4 && s_relay_popup_idx >= 0) power_relay_set_remote_failsafe_min(s_relay_popup_idx, s_min[sel]);
}

/* 2026-11-18(사용자 결정) — 원격 기기 연결 끊기(센스 장치 팝업의 끊기와 같음). 자리는 숨고 설정은 남음 */
static uint8_t s_remote_unpair_mac[6];
static void cb_remote_unpair_confirmed(void *ctx)
{
    (void)ctx;
    node_hub_unpair(s_remote_unpair_mac);
    teardown_relay_popup();
}

static void cb_relay_remote_disconnect(lv_event_t *e)
{
    (void)e;
    if (s_relay_popup_idx < 0 || !power_relay_remote_mac(s_relay_popup_idx, s_remote_unpair_mac)) return;
    char name[POWER_RELAY_ALIAS_MAX_LEN];
    const power_relay_config_t *cfg = power_relay_get_config(s_relay_popup_idx);
    if (cfg && cfg->alias[0]) snprintf(name, sizeof(name), "%s", power_relay_get_alias_display(s_relay_popup_idx));
    else relay_default_name(s_relay_popup_idx, name, sizeof(name));
    static char s_msg[96];
    snprintf(s_msg, sizeof(s_msg), "%s (%02X%02X%02X)\n%s", name, s_remote_unpair_mac[3], s_remote_unpair_mac[4], s_remote_unpair_mac[5],
             ui_str(STR_MSG_UNPAIR_CONFIRM));
    show_confirm_popup(s_msg, MODAL_KIND_NORMAL, cb_remote_unpair_confirmed, NULL);
}

static void build_relay_popup(int idx)
{
    if (s_relay_popup) return;  /* 이미 열려있음 */
    if (idx < 0 || idx >= POWER_RELAY_COUNT) return;
    s_relay_popup_idx = idx;
    const power_relay_config_t *cfg = power_relay_get_config(idx);
    /* 모델-뷰-Dirty 패턴(2026-09-17 사용자 설계): 글로벌(cfg)을 deep copy해서 편집용
     * 모델(s_relay_form)을 만들고, 같은 시점의 스냅샷(s_relay_popup_snapshot)을 따로 둠 —
     * Dirty = 이 둘을 구조체 통째로 비교 */
    s_relay_form = *cfg;
    s_relay_popup_snapshot = *cfg;
    s_relay_timer_form = *power_relay_get_timer(idx);       /* 2026-10-09 */
    if (!cfg->manual_override) s_relay_timer_form.manual_release_sec = 0;
    s_relay_timer_snapshot = s_relay_timer_form;

    lv_obj_t *popup = create_page_popup();
    s_relay_popup = popup;
    add_page_popup_header(popup, ui_str(STR_PANEL_POWER_CONTROL), cb_close_relay_popup, &s_relay_popup_title);
    lv_obj_set_style_pad_hor(popup, 12, 0);

    char default_name[POWER_RELAY_ALIAS_MAX_LEN];
    relay_default_name(idx, default_name, sizeof(default_name));

    /* Alias 행 — build_device_popup()과 동일 패턴(즉시 Apply) */
    lv_obj_t *alias_row = lv_obj_create(popup);
    lv_obj_set_size(alias_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(alias_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(alias_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(alias_row, 0, 0);
    lv_obj_set_style_pad_all(alias_row, 0, 0);
    lv_obj_set_style_pad_column(alias_row, 6, 0);

    lv_obj_t *alias_lbl = lv_label_create(alias_row);
    lv_label_set_text_fmt(alias_lbl, "%s:", ui_str(STR_LABEL_ALIAS));
    lv_obj_set_style_text_font(alias_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_relay_alias_ta = lv_textarea_create(alias_row);
    lv_textarea_set_one_line(s_relay_alias_ta, true);
    lv_textarea_set_max_length(s_relay_alias_ta, POWER_RELAY_ALIAS_MAX_LEN - 1);
    lv_textarea_set_placeholder_text(s_relay_alias_ta, default_name);
    if (cfg->alias[0] != '\0') lv_textarea_set_text(s_relay_alias_ta, power_relay_get_alias_display(idx));  /* 10-05 — 로마자 */
    lv_obj_set_flex_grow(s_relay_alias_ta, 1);
    lv_obj_set_style_text_font(s_relay_alias_ta, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_relay_alias_ta, cb_relay_text_ta_focused, LV_EVENT_FOCUSED, NULL);
    lv_obj_add_event_cb(s_relay_alias_ta, cb_relay_text_ta_focused, LV_EVENT_CLICKED, NULL);
    lv_obj_add_event_cb(s_relay_alias_ta, cb_relay_alias_ta_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 10-05 — 기준은 칸에 실제로 들어간 글자(로마자) — 손대지 않으면 Apply가 꺼져 있어 한글 별명을 덮어쓰지 않음 */
    strncpy(s_relay_alias_applied_text, lv_textarea_get_text(s_relay_alias_ta), sizeof(s_relay_alias_applied_text) - 1);
    s_relay_alias_applied_text[sizeof(s_relay_alias_applied_text) - 1] = '\0';
    s_relay_alias_apply_btn = lv_button_create(alias_row);
    lv_obj_add_event_cb(s_relay_alias_apply_btn, cb_relay_alias_apply_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_add_state(s_relay_alias_apply_btn, LV_STATE_DISABLED);
    lv_obj_t *alias_apply_lbl = lv_label_create(s_relay_alias_apply_btn);
    lv_label_set_text(alias_apply_lbl, ui_str(STR_BTN_APPLY));
    lv_obj_set_style_text_font(alias_apply_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-10-18(보릴 6단계, 사용자 결정) — 원격릴레이만: 통신이 끊기면 보릴이 이 시간 뒤 끔(10분/30분/1시간). 고르면 바로 저장
     * (보릴에는 다음 상태 응답 — 10초 안 — 으로 전달) */
    if (power_relay_is_remote(idx)) {
        lv_obj_t *fs_row = relay_make_pair_row(popup);
        lv_obj_t *fs_dd = relay_popup_dropdown_field(fs_row, STR_LABEL_REMOTE_FAILSAFE, ui_str(STR_OPT_REMOTE_FAILSAFE_LIST),
                                                     cb_relay_remote_failsafe_changed);
        uint16_t fm = power_relay_get_remote_failsafe_min(idx);
        lv_dropdown_set_selected(fs_dd, fm == 60 ? 3 : fm == 30 ? 2 : fm == 1 ? 0 : 1);
        /* 2026-11-18 — 연결 끊기(센스 장치 팝업과 같은 자리 개념: 팝업 안) */
        lv_obj_t *dc_row = relay_make_pair_row(popup);
        lv_obj_t *dc = lv_button_create(dc_row);
        lv_obj_add_event_cb(dc, cb_relay_remote_disconnect, LV_EVENT_CLICKED, NULL);
        lv_obj_t *dcl = lv_label_create(dc);
        lv_label_set_text(dcl, ui_str(STR_BTN_DISCONNECT));
        lv_obj_set_style_text_font(dcl, ui_font_get(UI_FONT_SIZE_18), 0);
    }

    if (!s_relay_keyboard) {
        s_relay_keyboard = lv_keyboard_create(lv_screen_active());
        lv_obj_add_event_cb(s_relay_keyboard, cb_relay_keyboard_hide, LV_EVENT_READY, NULL);
        lv_obj_add_event_cb(s_relay_keyboard, cb_relay_keyboard_hide, LV_EVENT_CANCEL, NULL);
    }
    lv_obj_add_flag(s_relay_keyboard, LV_OBJ_FLAG_HIDDEN);

    /* AI On/Off — 이 아래 회색판넬(문장골격+임계값+상세묶음) 전체와 무관하게 항상 보임.
     * 판넬 안 상세묶음(s_relay_advanced_box) 표시 여부만 이 스위치가 좌우함(2026-09-16 설계) */
    /* 2026-09-18(사용자 지시 — "(좌정렬)AI (우정렬)On off (좌정렬)Manual (우정렬)On Off로
     * 배치") — Trend/Min Hold 줄과 같은 relay_make_pair_row+relay_field_group 패턴(절반씩,
     * 각 절반은 label-왼쪽/control-오른쪽) 재사용 */
    /* 2026-11-12(사용자 설계) — 맨 위: 강제(상태 위에 얹힘). 그 아래 줄: 방식(강제가 풀리면 돌아갈 상태) + 적용 */
    relay_build_override_box(popup, cfg);
    lv_obj_t *ai_row = relay_make_pair_row(popup);

    /* 2026-10-09(사용자 설계) — 방식 + 적용(바뀐 게 있을 때만 켜짐). 2026-11-12 — 방식 = 미설정 / 타이머 / 센서 AI / 센서 수동 */
    s_relay_mode_dd = relay_popup_dropdown_field(ai_row, STR_LABEL_RELAY_MODE, ui_str(STR_OPT_RELAY_MODE_LIST), cb_relay_mode_changed);
    lv_dropdown_set_selected(s_relay_mode_dd, !cfg->active ? RELAY_MODE_UNSET
                                            : s_relay_timer_form.timer_mode ? RELAY_MODE_TIMER
                                            : (cfg->ai_mode ? RELAY_MODE_SENSOR_AI : RELAY_MODE_SENSOR_MANUAL));
    s_relay_chan_chosen = cfg->configured;   /* 2026-11-12(2-2) — 센서 조건을 입력한 적 없으면 채널부터 고름 */
    lv_obj_t *apply_header_row = ai_row;

    /* 2026-09-17(사용자 지시 — "Apply의 대상들 전체를 밝은 회색 판넬 위에 올리고, Apply는
     * 상단 우측으로") — 문장골격부터 마지막 필드(최소유지)까지 전부 이 판넬 안 */
    s_relay_gray_panel = lv_obj_create(popup);
    lv_obj_set_size(s_relay_gray_panel, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_relay_gray_panel, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_row(s_relay_gray_panel, 10, 0);
    lv_obj_set_style_bg_color(s_relay_gray_panel, lv_palette_lighten(LV_PALETTE_GREY, 3), 0);
    lv_obj_set_style_bg_opa(s_relay_gray_panel, LV_OPA_COVER, 0);

    s_relay_apply_btn = lv_button_create(apply_header_row);
    lv_obj_add_event_cb(s_relay_apply_btn, cb_relay_apply_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_add_state(s_relay_apply_btn, LV_STATE_DISABLED);  /* 값 안 바뀌면 비활성(2026-09-17) */
    s_relay_apply_lbl = lv_label_create(s_relay_apply_btn);
    lv_label_set_text(s_relay_apply_lbl, ui_str(STR_BTN_APPLY));
    lv_obj_set_style_text_font(s_relay_apply_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 문장형 골격(2026-09-17 사용자 최종 문구): Turn (On/Off) if (채널) (도달/미만) [값] +/-
     * [오차] [단위]. 이전엔 direction(2가지 상태) 하나만 저장하고 Y·Z 중 하나를 거기서
     * "정준화"해서 역산했었는데 — 2개의 독립값(Y·Z)을 1개의 파생값(direction)으로 뭉쳤다가
     * 되돌리려는 시도 자체가 정보손실이 있어 항상 둘 중 하나는 사용자가 고른 것과 다르게
     * 재구성됐음(반복 재현된 버그, 2026-09-17 사용자 지적 — "네가 '~면 ~을 ~해'라는 말을
     * 인과관계가 있다고 해석했나보네"). Y·Z는 서로 독립이므로 각각 저장된 원본 그대로 복원 —
     * "고정"도 "역산"도 없음. direction은 Apply 시점에 Y·Z로부터 한 번 계산해서 판정루프
     * 전용으로만 저장됨(power_relay.h 주석 참고) */
    /* 2026-10-03(사용자 결정 — 입력 칸은 언어와 상관없이 같은 배치) — 문장형을 줄 이름 + 칸으로: [동작][항목] 한 줄, [조건] 한 줄 */
    lv_obj_t *act_item_row = relay_make_pair_row(s_relay_gray_panel);
    lv_obj_t *act_group = relay_field_group(act_item_row, STR_LABEL_RELAY_ACTION);
    lv_obj_t *item_group = relay_field_group(act_item_row, STR_LABEL_RELAY_ITEM);
    s_relay_item_group = item_group;
    s_relay_act_item_row = act_item_row;   /* 2026-10-09 — 타이머면 동작·항목 줄 숨김 */
    lv_obj_t *sentence_row = lv_obj_create(s_relay_gray_panel);
    lv_obj_set_size(sentence_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(sentence_row, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(sentence_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(sentence_row, 0, 0);
    lv_obj_set_style_bg_opa(sentence_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(sentence_row, 0, 0);
    lv_obj_set_style_pad_column(sentence_row, 6, 0);
    s_relay_sentence_row = sentence_row;   /* 2026-10-09 — 타이머면 숨김 */
    lv_obj_t *cond_lbl = lv_label_create(sentence_row);
    lv_label_set_text(cond_lbl, ui_str(STR_LABEL_RELAY_CONDITION));
    lv_obj_set_style_text_font(cond_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_flex_grow(cond_lbl, 1);  /* 10-03(사용자 지시) — 조건 뒤 칸들은 오른쪽 정렬 */

    s_relay_action_word_dd = lv_dropdown_create(act_group);
    lv_obj_set_style_pad_ver(s_relay_action_word_dd, 7, 0);
    lv_dropdown_set_options(s_relay_action_word_dd, ui_str(STR_OPT_TURN_ACTION_LIST));
    lv_obj_set_style_text_font(s_relay_action_word_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_action_word_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(s_relay_action_word_dd, ui_str(STR_OPT_TURN_ACTION_LIST));
    lv_obj_add_event_cb(s_relay_action_word_dd, cb_relay_field_dirty, LV_EVENT_VALUE_CHANGED, NULL);
    lv_dropdown_set_selected(s_relay_action_word_dd, cfg->z_turns_on ? 0 : 1);  /* Z 원본 그대로 복원 */

    /* 2026-09-16(사용자 지적 — "글씨와 다운화살표가 겹쳐") — lv_dropdown 기본폭은 내용에 안
     * 맞춰지는 고정 130px(LV_DPI_DEF, lv_dropdown.c의 width_def 확인) — 옵션 문구가 길면
     * 화살표와 겹침. 기존 s_camera_select_dd(LV_DPI_DEF+50)와 동일하게 명시적으로 넓힘 */
    s_relay_chan_dd = lv_dropdown_create(item_group);
    lv_obj_set_style_pad_ver(s_relay_chan_dd, 7, 0);
    lv_dropdown_set_options(s_relay_chan_dd, ui_str(STR_OPT_CHAN_TYPE_LIST));
    lv_obj_set_style_text_font(s_relay_chan_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_chan_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(s_relay_chan_dd, ui_str(STR_OPT_CHAN_TYPE_LIST));
    lv_obj_add_event_cb(s_relay_chan_dd, cb_relay_chan_changed, LV_EVENT_VALUE_CHANGED, NULL);
    for (size_t i = 0; i < sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0]); i++) {
        if (s_relay_chan_type_values[i] == cfg->chan_type) { lv_dropdown_set_selected(s_relay_chan_dd, i); break; }
    }
    if (!s_relay_chan_chosen) lv_dropdown_set_text(s_relay_chan_dd, ui_str(STR_RELAY_CHOOSE_CHAN));   /* 2026-11-12(2-2) */

    s_relay_direction_word_dd = lv_dropdown_create(sentence_row);
    lv_obj_set_style_pad_ver(s_relay_direction_word_dd, 7, 0);
    lv_dropdown_set_options(s_relay_direction_word_dd, ui_str(STR_OPT_RISE_FALL_LIST));
    lv_obj_set_style_text_font(s_relay_direction_word_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_direction_word_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(s_relay_direction_word_dd, ui_str(STR_OPT_RISE_FALL_LIST));
    lv_obj_add_event_cb(s_relay_direction_word_dd, cb_relay_field_dirty, LV_EVENT_VALUE_CHANGED, NULL);
    lv_dropdown_set_selected(s_relay_direction_word_dd, cfg->y_rises ? 0 : 1);  /* Y 원본 그대로 복원 */

    /* [값] +/- [오차] [단위] — AI On/Off 무관 항상 표시, 탭하면 롤러 팝업(2026-09-17) */
    if (cfg->configured) {
        s_relay_center_value = (cfg->on_threshold + cfg->off_threshold) / 2.0f;
        s_relay_margin_value = fabsf(cfg->on_threshold - cfg->off_threshold) / 2.0f;
    } else {
        /* 2026-09-17(사용자 지적 — "온도 디폴트 안 나와, 온도를 선택해야 나와") —
         * configured=false면 on/off_threshold에 뭐가 들어있든(과거 0/0으로 저장된 적이
         * 있을 수도 있음) 신경쓰지 않고 채널 디폴트를 강제로 씀 — "사용자가 지정한 적이
         * 없으면 디폴트" 원칙을 팝업 오픈 시점에도 명시적으로 적용 */
        relay_default_center_margin_for_channel(cfg->chan_type, &s_relay_center_value, &s_relay_margin_value);
    }

    /* 2026-09-17(사용자 지적 — "롤러 팝업이 잘 안 떠") — 밑줄만 있는 순수 텍스트라 탭
     * 영역이 글자 폭/높이 딱 그만큼뿐이었음(패딩 0) — 이 앱에서 이미 쓰던 역상 컨트롤
     * (style_inverted_control: 짙은 배경+흰글씨+상하좌우 패딩)로 바꿔서 탭 영역 자체를
     * 넓힘 + "누를 수 있다"는 시각적 표시도 겸함(사용자 지시: "각각에 역상처리") */
    s_relay_value_lbl = lv_label_create(sentence_row);
    lv_obj_set_style_text_font(s_relay_value_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    style_inverted_control(s_relay_value_lbl);
    lv_obj_add_flag(s_relay_value_lbl, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_relay_value_lbl, cb_relay_value_tap, LV_EVENT_CLICKED, NULL);

    lv_obj_t *pm_lbl = lv_label_create(sentence_row);
    lv_label_set_text(pm_lbl, ui_str(STR_SENTENCE_PLUSMINUS));
    lv_obj_set_style_text_font(pm_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_relay_margin_lbl = lv_label_create(sentence_row);
    lv_obj_set_style_text_font(s_relay_margin_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    style_inverted_control(s_relay_margin_lbl);
    lv_obj_add_flag(s_relay_margin_lbl, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_relay_margin_lbl, cb_relay_margin_tap, LV_EVENT_CLICKED, NULL);

    s_relay_unit_lbl = lv_label_create(sentence_row);
    lv_obj_set_style_text_font(s_relay_unit_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    relay_update_units();  /* 단위 라벨 + 값 라벨 표시 자리수를 채널에 맞게 채움 */

    /* AI Off일 때만 보이는 상세 묶음 — Based on(+그룹선택/장치선택)+통계를 한 줄에(2026-09-17) */
    s_relay_advanced_box = lv_obj_create(s_relay_gray_panel);
    lv_obj_set_size(s_relay_advanced_box, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_relay_advanced_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_relay_advanced_box, 0, 0);
    lv_obj_set_style_bg_opa(s_relay_advanced_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_relay_advanced_box, 0, 0);
    lv_obj_set_style_pad_row(s_relay_advanced_box, 10, 0);

    lv_obj_t *basedon_row = lv_obj_create(s_relay_advanced_box);
    lv_obj_set_size(basedon_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(basedon_row, LV_FLEX_FLOW_ROW_WRAP);
    lv_obj_set_flex_align(basedon_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(basedon_row, 0, 0);
    lv_obj_set_style_bg_opa(basedon_row, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(basedon_row, 0, 0);
    lv_obj_set_style_pad_column(basedon_row, 8, 0);

    lv_obj_t *basedon_lbl = lv_label_create(basedon_row);
    lv_label_set_text(basedon_lbl, ui_str(STR_LABEL_BASED_ON));
    lv_obj_set_style_text_font(basedon_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    s_relay_basedon_dd = lv_dropdown_create(basedon_row);
    lv_obj_set_style_pad_ver(s_relay_basedon_dd, 7, 0);
    lv_dropdown_set_options(s_relay_basedon_dd, ui_str(STR_OPT_BASEDON_LIST));
    lv_obj_set_style_text_font(s_relay_basedon_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_basedon_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(s_relay_basedon_dd, ui_str(STR_OPT_BASEDON_LIST));
    lv_obj_add_event_cb(s_relay_basedon_dd, cb_relay_basedon_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_dropdown_set_selected(s_relay_basedon_dd, (uint16_t)cfg->source_kind);

    s_relay_group_choice_dd = lv_dropdown_create(basedon_row);
    lv_obj_set_style_pad_ver(s_relay_group_choice_dd, 7, 0);
    lv_dropdown_set_options(s_relay_group_choice_dd, ui_str(STR_OPT_GROUP_CHOICE_TEMP_LIST));
    lv_obj_set_style_text_font(s_relay_group_choice_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_group_choice_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(s_relay_group_choice_dd, ui_str(STR_OPT_GROUP_CHOICE_TEMP_LIST));
    lv_obj_add_event_cb(s_relay_group_choice_dd, cb_relay_field_dirty, LV_EVENT_VALUE_CHANGED, NULL);
    {
        int gc_idx = (cfg->group == POWER_GROUP_AGAR) ? 2 : (cfg->precise ? 1 : 0);
        lv_dropdown_set_selected(s_relay_group_choice_dd, (uint16_t)gc_idx);
    }

    s_relay_device_dd = lv_dropdown_create(basedon_row);
    lv_obj_set_style_pad_ver(s_relay_device_dd, 7, 0);
    lv_obj_set_style_text_font(s_relay_device_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_device_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_relay_device_dd, cb_relay_field_dirty, LV_EVENT_VALUE_CHANGED, NULL);
    relay_rebuild_device_dropdown();
    for (int i = 0; i < s_relay_device_dd_count; i++) {
        if (memcmp(s_relay_device_dd_macs[i], cfg->device_mac, 6) == 0) { lv_dropdown_set_selected(s_relay_device_dd, i); break; }
    }

    /* 2026-09-17(사용자 지시 — "Statistic 라벨 텍스트는 제거") */
    s_relay_source_stat_dd = lv_dropdown_create(basedon_row);
    lv_obj_set_style_pad_ver(s_relay_source_stat_dd, 7, 0);
    lv_dropdown_set_options(s_relay_source_stat_dd, ui_str(STR_OPT_SOURCE_STAT_LIST));
    lv_obj_set_style_text_font(s_relay_source_stat_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_relay_source_stat_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    ui_dropdown_apply_variable_width(s_relay_source_stat_dd, ui_str(STR_OPT_SOURCE_STAT_LIST));
    lv_obj_add_event_cb(s_relay_source_stat_dd, cb_relay_field_dirty, LV_EVENT_VALUE_CHANGED, NULL);
    lv_dropdown_set_selected(s_relay_source_stat_dd, (uint16_t)cfg->stat);

    lv_obj_t *trend_pair = relay_make_pair_row(s_relay_advanced_box);
    lv_obj_t *trend_switch_group = relay_field_group(trend_pair, STR_LABEL_TREND_ENABLE);
    s_relay_trend_switch = lv_switch_create(trend_switch_group);
    if (cfg->trend_enable) lv_obj_add_state(s_relay_trend_switch, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_relay_trend_switch, cb_relay_trend_switch_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 2026-09-18(사용자 지시 — "자유로울 필요가 없어보여서 드랍다운이 좋겠어") — 텍스트입력
     * 대신 프리셋 드랍다운(코드 자체가 "값은 항상 목록 안"을 강제 — 오늘 배운 원칙) */
    s_relay_trend_window_dd = relay_popup_dropdown_field(trend_pair, STR_LABEL_TREND_WINDOW,
                                                            ui_str(STR_OPT_TREND_SAMPLE_LIST), cb_relay_field_dirty);
    {
        int ti = find_value_index(s_relay_trend_sample_values,
            sizeof(s_relay_trend_sample_values) / sizeof(s_relay_trend_sample_values[0]), cfg->trend_sample_count);
        lv_dropdown_set_selected(s_relay_trend_window_dd, (uint16_t)(ti >= 0 ? ti : 0));
    }
    if (!cfg->trend_enable) lv_obj_add_state(s_relay_trend_window_dd, LV_STATE_DISABLED);

    /* 2026-09-18(사용자 지시 — "Min hold도 trend처럼... 오른쪽에") — 왼쪽 칸은 지금은
     * 비워두고(나중에 채울 수 있게) Min Hold를 Trend Samples와 같은 오른쪽 칸에 배치 */
    lv_obj_t *min_hold_pair = relay_make_pair_row(s_relay_advanced_box);
    lv_obj_t *min_hold_spacer = lv_obj_create(min_hold_pair);
    lv_obj_set_flex_grow(min_hold_spacer, 1);
    lv_obj_set_height(min_hold_spacer, LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(min_hold_spacer, 0, 0);
    lv_obj_set_style_bg_opa(min_hold_spacer, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(min_hold_spacer, 0, 0);
    s_relay_min_hold_dd = relay_popup_dropdown_field(min_hold_pair, STR_LABEL_MIN_HOLD,
                                                        ui_str(STR_OPT_MIN_HOLD_LIST), cb_relay_field_dirty);
    {
        int mi = find_value_index(s_relay_min_hold_values,
            sizeof(s_relay_min_hold_values) / sizeof(s_relay_min_hold_values[0]), cfg->min_hold_sec);
        lv_dropdown_set_selected(s_relay_min_hold_dd, (uint16_t)(mi >= 0 ? mi : 0));
    }

    relay_build_timer_box(s_relay_gray_panel);   /* 2026-10-09 — 방식 = 타이머일 때 보이는 칸 */
    relay_apply_row_visibility();
}

/* 2026-10-09(사용자 결정) — 주화면 전원 아이콘 지름길·경고 창·강제 스위치는 없앰(강제는 방식 중 하나, 적용으로 반영).
 * relay_apply_override는 웹 API(/api/relay/override, 예전 호환)용으로 남김 */
static void relay_apply_override(int idx, bool want_on)
{
    power_relay_config_t cfg = *power_relay_get_config(idx);
    cfg.manual_override = true;
    cfg.manual_override_on = want_on;
    power_relay_set_config(idx, &cfg);
    /* 팝업이 열려있는 채로 트리거된 경우, 팝업의 모델/스냅샷/화면도 같이 맞춤 — Alias-Apply가
     * s_relay_form/snapshot을 동기화하던 것과 같은 이유(2026-09-17 패턴 재사용): 안 맞추면
     * 바깥 Apply가 이 변경을 되돌리거나 dirty가 어긋남 */
    if (s_relay_popup && s_relay_ovr_dd && idx == s_relay_popup_idx) {
        s_relay_form.manual_override = true;
        s_relay_form.manual_override_on = want_on;
        s_relay_popup_snapshot = s_relay_form;   /* 2026-10-09 — 강제는 방식(AI 등)을 바꾸지 않음 */
        lv_dropdown_set_selected(s_relay_ovr_dd, want_on ? 1 : 2);   /* 2026-11-12 — 강제 칸(방식과 따로) */
        relay_apply_row_visibility();
        if (s_relay_apply_btn) lv_obj_add_state(s_relay_apply_btn, LV_STATE_DISABLED);
    }
}

static void cb_power_dash_row_clicked(lv_event_t *e)
{
    lv_obj_t *row = lv_event_get_target(e);
    uintptr_t idx = (uintptr_t)lv_obj_get_user_data(row);
    if ((int)idx >= POWER_RELAY_COUNT) return;
    build_relay_popup((int)idx);
}

/* 2026-09-08(재설계) — 설정 콘텐츠만 지움(s_option_content 안 자식들, lv_obj_clean) — 팝업
 * 자체(s_option_popup)는 안 건드림(로그로 바꿔치기할 때도 씀). 카메라/센서 연결목록의
 * 캐시(행 개수/오브젝트배열)도 같이 리셋 — 안 그러면 웹 인젝션(find_camera_row_by_mac 등)이
 * 이미 지워진 행을 계속 가리킬 수 있음 */
static void teardown_option_tab(void)
{
    size_t heap_before_close = MEMDIAG_HEAP();
    /* 2026-09-08(연결 기능 주화면 이관) — s_camera_list_timer/s_sensor_list_timer와 그
     * 대상(s_camera_list/s_sensor_list, 이제 "대기중" 목록)은 더 이상 이 팝업 소유가
     * 아니라 주화면에 상주(ui_init()에서 한 번만 생성, 여기서 손 안 댐) */
    lv_obj_clean(s_option_content);
    size_t heap_after_close = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG settings content cleared: internal %u -> %u (freed %d bytes)",
             (unsigned)heap_before_close, (unsigned)heap_after_close,
             (int)heap_after_close - (int)heap_before_close);
    memset(s_group_title, 0, sizeof(s_group_title));  /* 제어기/측정기/영상/시스템 그룹박스 제목 4개 */
    s_lang_label = NULL;
    s_btn_ko = NULL;
    s_btn_en = NULL;
    /* 2026-09-18 — 촬영주기/AGC/AEC/XCLK 위젯은 이제 장치별 설정 팝업 소속이라 여기서 안
     * 만들어짐(cb_close_device_popup()이 정리함) */
    s_response_interval_label = NULL;
    s_response_interval_dd = NULL;
    s_response_help_label = NULL;
    s_adaptive_response_label = NULL;
    s_adaptive_response_dd = NULL;
    s_adaptive_help_label = NULL;
    s_screen_off_label = NULL;
    s_screen_off_dd = NULL;
    s_restart_label = NULL;
    s_pin_state_label = NULL;
    s_pin_row_label = NULL;
    s_pin_change_btn_lbl = NULL;
    s_auto_lock_label = NULL;
    s_auto_lock_dd = NULL;
    s_restart_btn_lbl = NULL;
    s_time_label = NULL;
    s_time_value_label = NULL;
    s_time_set_btn_lbl = NULL;
    s_network_label = NULL;
    s_network_mode_dd = NULL;
    s_network_right_label = NULL;
    s_network_find_btn = NULL;
    s_network_find_lbl = NULL;
    s_auto_connect_known_switch = NULL;
    s_auto_connect_known_label = NULL;
    s_auto_connect_new_switch = NULL;
    s_auto_connect_new_label = NULL;
    s_slots_label = NULL;
}

/* 2026-09-08(재설계) — s_option_content(설정 팝업의 헤더 아래 콘텐츠 영역) 안에 설정
 * 내용을 지음. 팝업 자체가 이미 열려있다는 전제(cb_settings_btn_tap/로그↔설정 바꿔치기가
 * 호출) — 여기선 이미 지어져있는지 체크 안 함(호출자가 teardown 먼저 보장) */
static void build_option_tab(void)
{
    /* 2026-09-07(임시 진단 — 사용자 지시: "메모리가 더 줄어든 것 같아") — 통계탭과 동일 기법,
     * 설정탭(카메라/센서/시스템 그룹박스 전체) 위젯 생성 구간만 잘라서 측정 */
    size_t heap_before_option_tab = MEMDIAG_HEAP();
    lv_obj_t *option_page = s_option_content;
    lv_obj_set_style_pad_hor(option_page, 5, 0);
    /* dashboard_page와 같은 이유로 절반(10px) 축소(2026-08-09) — 그룹박스-화면 가장자리
     * 간격 + 그룹박스 사이 세로 간격 */
    lv_obj_set_style_pad_hor(option_page, 5, 0);  /* screen-edge gap 추가로 절반(2026-08-09) */
    lv_obj_set_style_pad_row(option_page, 5, 0);  /* inter-panel gap 추가로 절반(2026-08-09) */
    lv_obj_set_style_pad_top(option_page, 5, 0);  /* 추가로 절반(2026-08-09) */
    lv_obj_set_style_bg_color(option_page, lv_palette_lighten(LV_PALETTE_GREY, 2), 0);
    lv_obj_set_style_bg_opa(option_page, LV_OPA_COVER, 0);

    /* 그룹박스 4개(세로로 나열): 제어기/측정기/영상/시스템 — 내용은 아직 시스템(언어
     * 전환)만 채움, 나머지는 제목만 있는 빈 틀. 언어 행: 라벨 왼쪽 정렬 + 선택
     * 버튼(한글/English) 오른쪽 정렬, 선택된 버튼은 다른 색으로 표시 */
    lv_obj_t *cntl_box = create_group_box(option_page, STR_GROUP_CNTL);

    /* 언어 행 — lv_list로 감쌌던 걸 제거(2026-08-09, 사용자 지적: lv_list는 회색
     * 배경+테두리가 있는 카드 스타일이 기본이라 영상/시스템 그룹(일반 컨테이너 직접 자식,
     * 아래 capture_row/response_row/time_row 참고)과 판넬 간 수직 간격/배경이 눈에 띄게
     * 다르게 보였음 — 다른 그룹들과 똑같이 group box(cntl_box)의 직접 자식으로 둠 */
    lv_obj_t *cntl_row = lv_obj_create(cntl_box);
    lv_obj_set_size(cntl_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(cntl_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(cntl_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(cntl_row, 0, 0);
    lv_obj_set_style_pad_hor(cntl_row, 12, 0);
    lv_obj_set_style_pad_ver(cntl_row, 0, 0);  /* row 자체 상하 padding — 용어정의 후 0으로(2026-08-09) */

    s_lang_label = lv_label_create(cntl_row);
    lv_label_set_text(s_lang_label, ui_str(STR_LABEL_LANGUAGE));
    lv_obj_set_style_text_font(s_lang_label, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *btn_group = lv_obj_create(cntl_row);
    lv_obj_set_size(btn_group, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(btn_group, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_all(btn_group, 0, 0);
    lv_obj_set_style_border_width(btn_group, 0, 0);

    /* 버튼 대신 라디오버튼(체크박스를 원형 인디케이터로 스타일링, LVGL엔 전용 라디오
     * 위젯이 없음) — 하나 선택하면 다른 하나는 클릭 콜백에서 수동으로 해제 */
    /* 2026-09-08(사용자 지시 — TTF/한글 임시 비활성 실험) — 라벨을 영문("Korean")으로
     * 바꾸고 비활성화. 한글 관련 코드/데이터는 안 지움(나중에 되살릴 수도 있다고 하심) —
     * 그냥 지금은 못 누르게만 함 */
    s_btn_ko = lv_checkbox_create(btn_group);
    lv_checkbox_set_text(s_btn_ko, "Korean");
    lv_obj_set_style_text_font(s_btn_ko, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_radius(s_btn_ko, LV_RADIUS_CIRCLE, LV_PART_INDICATOR);
    lv_obj_add_event_cb(s_btn_ko, cb_lang_ko, LV_EVENT_CLICKED, NULL);
    lv_obj_add_state(s_btn_ko, LV_STATE_DISABLED);

    s_btn_en = lv_checkbox_create(btn_group);
    lv_checkbox_set_text(s_btn_en, "English");
    lv_obj_set_style_radius(s_btn_en, LV_RADIUS_CIRCLE, LV_PART_INDICATOR);
    lv_obj_add_event_cb(s_btn_en, cb_lang_en, LV_EVENT_CLICKED, NULL);
    lv_obj_add_state(s_btn_en, LV_STATE_DISABLED);

    update_lang_buttons();  /* 초기 선택 상태(기본 UI_LANG_KO) 반영 */

    /* 자동연결 스위치 2개(2026-09-08, 사용자 설계 — 연결 기능 주화면 이관).
     * 2026-09-09(사용자 지시 — "이 두 줄은 System이 아니고 CNTL로 옮겨") — 시스템
     * 그룹박스에서 CNTL 그룹박스로 이동. "신규 접속 장치"가 "이전 연결 장치"를 사실상
     * 포함하는 더 넓은 옵션이라(사용자 설계) 위쪽에 둠(순서 반대로) */
    lv_obj_t *auto_new_row = lv_obj_create(cntl_box);
    lv_obj_set_size(auto_new_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(auto_new_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(auto_new_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(auto_new_row, 0, 0);
    lv_obj_set_style_pad_hor(auto_new_row, 12, 0);
    lv_obj_set_style_pad_ver(auto_new_row, 0, 0);

    s_auto_connect_new_label = lv_label_create(auto_new_row);
    lv_label_set_text(s_auto_connect_new_label, ui_str(STR_LABEL_AUTO_CONNECT_NEW));
    lv_obj_set_style_text_font(s_auto_connect_new_label, ui_font_get(UI_FONT_SIZE_18), 0);

    s_auto_connect_new_switch = lv_switch_create(auto_new_row);
    if (device_config_get_auto_connect_new()) lv_obj_add_state(s_auto_connect_new_switch, LV_STATE_CHECKED);
    lv_obj_add_event_cb(s_auto_connect_new_switch, cb_auto_connect_new_changed, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *auto_known_row = lv_obj_create(cntl_box);
    lv_obj_set_size(auto_known_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(auto_known_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(auto_known_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(auto_known_row, 0, 0);
    lv_obj_set_style_pad_hor(auto_known_row, 12, 0);
    lv_obj_set_style_pad_ver(auto_known_row, 0, 0);

    s_auto_connect_known_label = lv_label_create(auto_known_row);
    lv_label_set_text(s_auto_connect_known_label, ui_str(STR_LABEL_AUTO_CONNECT_KNOWN));
    lv_obj_set_style_text_font(s_auto_connect_known_label, ui_font_get(UI_FONT_SIZE_18), 0);

    s_auto_connect_known_switch = lv_switch_create(auto_known_row);
    if (device_config_get_auto_connect_known()) lv_obj_add_state(s_auto_connect_known_switch, LV_STATE_CHECKED);
    if (device_config_get_auto_connect_new()) {
        lv_obj_add_state(s_auto_connect_known_switch, LV_STATE_CHECKED);
        lv_obj_add_state(s_auto_connect_known_switch, LV_STATE_DISABLED);
    }
    lv_obj_add_event_cb(s_auto_connect_known_switch, cb_auto_connect_known_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 2026-10-28(사용자 설계 — 고정 자리) — 센서·캠 자리 목록(전원이 꺼져 대기 목록에 안 보이는 보드의 자리도 여기서 완전히 지움) */
    lv_obj_t *slots_row = lv_obj_create(cntl_box);
    lv_obj_set_size(slots_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(slots_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(slots_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(slots_row, 0, 0);
    lv_obj_set_style_pad_hor(slots_row, 12, 0);
    lv_obj_set_style_pad_ver(slots_row, 0, 0);
    s_slots_label = lv_label_create(slots_row);
    lv_label_set_text(s_slots_label, ui_str(STR_LABEL_SLOTS));
    lv_obj_set_style_text_font(s_slots_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_t *slots_view_btn = lv_button_create(create_row_right_cluster(slots_row));
    lv_obj_add_event_cb(slots_view_btn, cb_option_slots_btn_tap, LV_EVENT_CLICKED, NULL);
    lv_obj_t *slots_view_lbl = lv_label_create(slots_view_btn);
    lv_label_set_text(slots_view_lbl, ui_str(STR_BTN_VIEW));
    lv_obj_set_style_text_font(slots_view_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 재시작 버튼 — 물리적 전원 재연결 없이 소프트 리셋(2026-08-01, 사용자 요청) */
    lv_obj_t *restart_row = lv_obj_create(cntl_box);
    lv_obj_set_size(restart_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(restart_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(restart_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(restart_row, 0, 0);
    lv_obj_set_style_pad_hor(restart_row, 12, 0);
    lv_obj_set_style_pad_ver(restart_row, 0, 0);

    s_restart_label = lv_label_create(restart_row);
    lv_label_set_text(s_restart_label, ui_str(STR_LABEL_RESTART_DEVICE));
    lv_obj_set_style_text_font(s_restart_label, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *restart_btn = lv_button_create(restart_row);
    lv_obj_add_event_cb(restart_btn, cb_restart_btn, LV_EVENT_CLICKED, NULL);
    s_restart_btn_lbl = lv_label_create(restart_btn);
    lv_label_set_text(s_restart_btn_lbl, ui_str(STR_BTN_RESTART));
    lv_obj_set_style_text_font(s_restart_btn_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 네트워크 행(2026-08-29 설계, 2026-09-07 재정렬 — 사용자 지시: "레이블-공백-우정렬
     * 값/드랍다운 버튼 형식으로 통일") — [라벨:좌][공백][독립/종속 드롭다운 + IP/SSID/찾기
     * 버튼:우 묶음]. 다른 설정행들과 동일하게 create_row_right_cluster로 묶어 라벨과
     * 2분할되게 함(구 방식: 좌/우 flex_grow(1) 3분할 — 드롭다운이 가운데 애매하게 떴었음) */
    lv_obj_t *network_row = lv_obj_create(cntl_box);
    lv_obj_set_size(network_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(network_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(network_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(network_row, 0, 0);
    lv_obj_set_style_pad_hor(network_row, 12, 0);
    lv_obj_set_style_pad_ver(network_row, 0, 0);

    s_network_label = lv_label_create(network_row);
    lv_label_set_text(s_network_label, ui_str(STR_LABEL_NETWORK));
    lv_obj_set_style_text_font(s_network_label, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *network_cluster = create_row_right_cluster(network_row);

    s_network_mode_dd = lv_dropdown_create(network_cluster);
    lv_obj_set_style_pad_ver(s_network_mode_dd, 7, 0);  /* 2026-09-07 — 위아래 패딩 절반 */
    {
        char opts[64];
        snprintf(opts, sizeof(opts), "%s\n%s", ui_str(STR_NETWORK_MODE_AP), ui_str(STR_NETWORK_MODE_STA));
        lv_dropdown_set_options(s_network_mode_dd, opts);
    }
    lv_dropdown_set_selected(s_network_mode_dd, device_config_get_wifi_ap_mode() ? 0 : 1);
    lv_obj_set_style_text_font(s_network_mode_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_network_mode_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_network_mode_dd, cb_network_mode_changed, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *network_right = lv_obj_create(network_cluster);
    lv_obj_set_size(network_right, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(network_right, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(network_right, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(network_right, 0, 0);
    lv_obj_set_style_pad_all(network_right, 0, 0);

    s_network_right_label = lv_label_create(network_right);
    lv_obj_set_style_text_font(s_network_right_label, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-08-29(사용자 지시) — 이 행만 특수해서(값 표시 겸 변경 진입점) 다른 화면의
     * 꽉 찬 버튼과 다르게, 아이폰 설정 스타일(값 라벨 + 옆에 눌리는 화살표)로 만듦. 순수
     * lv_obj 컨테이너를 클릭 가능하게 만들어서 "버튼처럼 안 보이지만 눌리는" 형태 —
     * Sens 대시보드의 리스트타일+화살표 전례와 같은 계열이지만 그건 너무 작았다고 해서
     * 폭은 표준 액션버튼의 2배(아래 s_action_btn_width*2), 폰트도 본문과 동일 18pt로 키움 */
    s_network_find_btn = lv_obj_create(network_right);
    lv_obj_remove_style_all(s_network_find_btn);
    lv_obj_set_height(s_network_find_btn, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(s_network_find_btn, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(s_network_find_btn, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_all(s_network_find_btn, 6, 0);  /* 터치 타겟 여유 */
    lv_obj_add_flag(s_network_find_btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_network_find_btn, cb_network_find_btn, LV_EVENT_CLICKED, NULL);

    s_network_find_lbl = lv_label_create(s_network_find_btn);
    lv_label_set_text(s_network_find_lbl, ui_str(STR_BTN_FIND));
    lv_obj_set_style_text_font(s_network_find_lbl, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_style(s_network_find_lbl, &style_text_muted, 0);  /* 아이폰 설정처럼 값은 톤 낮춤 */
    lv_obj_set_flex_grow(s_network_find_lbl, 1);
    lv_label_set_long_mode(s_network_find_lbl, LV_LABEL_LONG_DOT);  /* 긴 SSID는 말줄임 */

    lv_obj_t *network_chevron = lv_label_create(s_network_find_btn);
    lv_label_set_text(network_chevron, ">");  /* 유니코드 화살표(›) 대신 순수 ASCII —
                                                  글씨체 글리프 누락 위험 회피(RS485 프로젝트
                                                  한글 미지원 폰트로 겪은 것과 같은 함정) */
    lv_obj_set_style_text_font(network_chevron, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_style(network_chevron, &style_text_muted, 0);

    refresh_network_right_zone();  /* 부팅 직후 현재 상태 즉시 반영(빈 채로 안 보이게) */

    /* 2026-09-08(연결 기능 주화면 이관) — 측정기(Sensor) 그룹박스 자체를 제거함. 대기중/
     * 연결됨 리스트와 측정주기 행 둘 다 주화면(Sensor 판넬)+개별설정 팝업으로 이관돼서 이
     * 그룹박스엔 남는 내용이 없었음 */

    /* 2026-09-18(사용자 지시 — "카메라 관련 설정들을... 캠마다 다르게 설정할 수 있도록",
     * "설정팝업의 카메라 판넬 내용은 이제 필요 없어져") — 영상(Camera) 그룹박스 자체를
     * 제거함. 촬영주기/AGC/AEC/XCLK 전부 카메라별(mac) 설정으로 재설계되어 장치별 설정
     * 팝업(build_device_popup(), 카메라 행 탭 시)으로 이관됨 — 설정 화면에 남는 내용 없음 */

    /* 시스템(System) 그룹박스 — 응답성(연결성/절전, 전체 공통 하나) 행. 촬영주기와 같은
     * [라벨][드롭다운][Apply] 인라인 레이아웃 */
    lv_obj_t *system_group_box = create_group_box(option_page, STR_GROUP_SYSTEM);

    lv_obj_t *response_row = lv_obj_create(system_group_box);
    lv_obj_set_size(response_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(response_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(response_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(response_row, 0, 0);
    lv_obj_set_style_pad_hor(response_row, 12, 0);
    lv_obj_set_style_pad_ver(response_row, 0, 0);

    s_response_interval_label = lv_label_create(response_row);
    lv_label_set_text(s_response_interval_label, ui_str(STR_LABEL_RESPONSE_INTERVAL));
    lv_obj_set_style_text_font(s_response_interval_label, ui_font_get(UI_FONT_SIZE_18), 0);

    s_response_interval_dd = lv_dropdown_create(response_row);  /* 2026-09-27 — 적용 버튼 없음, 선택 즉시 저장 */
    lv_obj_set_style_pad_ver(s_response_interval_dd, 7, 0);  /* 2026-09-07 — 위아래 패딩 절반 */
    lv_dropdown_set_options(s_response_interval_dd, ui_str(STR_OPT_RESPONSE_INTERVAL_LIST));
    int response_idx = find_value_index(s_response_interval_values,
        sizeof(s_response_interval_values) / sizeof(s_response_interval_values[0]),
        device_config_get_response_interval_sec());
    lv_dropdown_set_selected(s_response_interval_dd, (uint16_t)(response_idx >= 0 ? response_idx : 0));
    lv_obj_set_style_text_font(s_response_interval_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_response_interval_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_response_interval_dd, cb_response_interval_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 응답성 도움말 행(2026-08-10) — 드롭다운/버튼 없이 라벨 하나만, response_row 바로
     * 아래 형제 행(time_row와 같은 방식으로 system_group_box에 얹음) */
    lv_obj_t *response_help_row = lv_obj_create(system_group_box);
    lv_obj_set_size(response_help_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(response_help_row, 0, 0);
    lv_obj_set_style_pad_hor(response_help_row, 12, 0);
    lv_obj_set_style_pad_ver(response_help_row, 0, 0);

    s_response_help_label = lv_label_create(response_help_row);
    lv_obj_set_width(s_response_help_label, LV_PCT(100));
    lv_label_set_long_mode(s_response_help_label, LV_LABEL_LONG_WRAP);
    lv_obj_add_style(s_response_help_label, &style_text_muted, 0);
    lv_obj_set_style_text_font(s_response_help_label, ui_font_get(UI_FONT_SIZE_18), 0);
    update_response_help_text();  /* 부팅 직후 현재 선택값 반영 */

    /* 적응형 반응시간 행(2026-08-10) — 응답성 행과 같은 [라벨][드롭다운][Apply] 구조.
     * CAM에 안 보내는 Cntl 내부값(node_hub.c의 node_hub_note_user_action 참고) */
    lv_obj_t *adaptive_row = lv_obj_create(system_group_box);
    lv_obj_set_size(adaptive_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(adaptive_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(adaptive_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(adaptive_row, 0, 0);
    lv_obj_set_style_pad_hor(adaptive_row, 12, 0);
    lv_obj_set_style_pad_ver(adaptive_row, 0, 0);

    s_adaptive_response_label = lv_label_create(adaptive_row);
    lv_label_set_text(s_adaptive_response_label, ui_str(STR_LABEL_ADAPTIVE_RESPONSE));
    lv_obj_set_style_text_font(s_adaptive_response_label, ui_font_get(UI_FONT_SIZE_18), 0);

    s_adaptive_response_dd = lv_dropdown_create(adaptive_row);  /* 2026-09-27 — 적용 버튼 없음, 선택 즉시 저장 */
    lv_obj_set_style_pad_ver(s_adaptive_response_dd, 7, 0);  /* 2026-09-07 — 위아래 패딩 절반 */
    lv_dropdown_set_options(s_adaptive_response_dd, ui_str(STR_OPT_ADAPTIVE_RESPONSE_LIST));
    int adaptive_idx = find_value_index(s_adaptive_response_values,
        sizeof(s_adaptive_response_values) / sizeof(s_adaptive_response_values[0]),
        device_config_get_adaptive_response_sec());
    lv_dropdown_set_selected(s_adaptive_response_dd, (uint16_t)(adaptive_idx >= 0 ? adaptive_idx : 0));
    lv_obj_set_style_text_font(s_adaptive_response_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_adaptive_response_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_adaptive_response_dd, cb_adaptive_response_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 적응형 반응시간 도움말 행 — response_help_row와 같은 구조(고정 문구 하나뿐, 값별로 안 바뀜) */
    lv_obj_t *adaptive_help_row = lv_obj_create(system_group_box);
    lv_obj_set_size(adaptive_help_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(adaptive_help_row, 0, 0);
    lv_obj_set_style_pad_hor(adaptive_help_row, 12, 0);
    lv_obj_set_style_pad_ver(adaptive_help_row, 0, 0);

    s_adaptive_help_label = lv_label_create(adaptive_help_row);
    lv_obj_set_width(s_adaptive_help_label, LV_PCT(100));
    lv_label_set_long_mode(s_adaptive_help_label, LV_LABEL_LONG_WRAP);
    lv_obj_add_style(s_adaptive_help_label, &style_text_muted, 0);
    lv_obj_set_style_text_font(s_adaptive_help_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_label_set_text(s_adaptive_help_label, ui_str(STR_HELP_ADAPTIVE_RESPONSE));

    /* 2026-09-29(사용자 설계) — 화면 자동 꺼짐 행(CNTL 그룹 맨 아래 — 사용자 지시). 적응형 반응시간 행과 같은 구조,
     * 선택 즉시 저장 */
    lv_obj_t *screen_off_row = lv_obj_create(cntl_box);
    lv_obj_set_size(screen_off_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(screen_off_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(screen_off_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(screen_off_row, 0, 0);
    lv_obj_set_style_pad_hor(screen_off_row, 12, 0);
    lv_obj_set_style_pad_ver(screen_off_row, 0, 0);

    s_screen_off_label = lv_label_create(screen_off_row);
    lv_label_set_text(s_screen_off_label, ui_str(STR_LABEL_SCREEN_OFF));
    lv_obj_set_style_text_font(s_screen_off_label, ui_font_get(UI_FONT_SIZE_18), 0);

    s_screen_off_dd = lv_dropdown_create(screen_off_row);
    lv_obj_set_style_pad_ver(s_screen_off_dd, 7, 0);
    lv_dropdown_set_options(s_screen_off_dd, ui_str(STR_OPT_SCREEN_OFF_LIST));
    int screen_idx = find_value_index(s_screen_off_values,
        sizeof(s_screen_off_values) / sizeof(s_screen_off_values[0]), device_config_get_screen_off_min());
    lv_dropdown_set_selected(s_screen_off_dd, (uint16_t)(screen_idx >= 0 ? screen_idx : 0));
    lv_obj_set_style_text_font(s_screen_off_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_screen_off_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_screen_off_dd, cb_screen_off_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 시각설정 행(2026-08-09) — [라벨][현재시각][설정] 인라인, 응답성 행과 같은 구조 */
    lv_obj_t *time_row = lv_obj_create(system_group_box);
    lv_obj_set_size(time_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(time_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(time_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(time_row, 0, 0);
    lv_obj_set_style_pad_hor(time_row, 12, 0);
    lv_obj_set_style_pad_ver(time_row, 0, 0);

    s_time_label = lv_label_create(time_row);
    lv_label_set_text(s_time_label, ui_str(STR_LABEL_TIME));
    lv_obj_set_style_text_font(s_time_label, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *time_right = create_row_right_cluster(time_row);

    s_time_value_label = lv_label_create(time_right);
    lv_obj_add_style(s_time_value_label, &style_text_muted, 0);
    lv_obj_set_style_text_font(s_time_value_label, ui_font_get(UI_FONT_SIZE_18), 0);
    refresh_clock(NULL);  /* 다음 1초 tick 전까지 빈 채로 안 보이게 즉시 한 번 채움(로고부제와 동일 이유) */

    lv_obj_t *time_set_btn = lv_button_create(time_right);
    lv_obj_add_event_cb(time_set_btn, cb_settime_btn, LV_EVENT_CLICKED, NULL);
    s_time_set_btn_lbl = lv_label_create(time_set_btn);
    lv_label_set_text(s_time_set_btn_lbl, ui_str(STR_BTN_SET_TIME));
    lv_obj_set_style_text_font(s_time_set_btn_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-11-23(사용자 결정 — PIN 잠금) — 시스템 그룹 PIN 행 [PIN][설정됨][변경] (예전 CNTL 그룹 웹 비밀번호 행을 옮겨 바꿈) */
    lv_obj_t *pin_row = lv_obj_create(system_group_box);
    lv_obj_set_size(pin_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(pin_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(pin_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(pin_row, 0, 0);
    lv_obj_set_style_pad_hor(pin_row, 12, 0);
    lv_obj_set_style_pad_ver(pin_row, 0, 0);
    s_pin_row_label = lv_label_create(pin_row);
    lv_label_set_text(s_pin_row_label, ui_str(STR_LABEL_PIN));
    lv_obj_set_style_text_font(s_pin_row_label, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_t *pin_right = create_row_right_cluster(pin_row);
    s_pin_state_label = lv_label_create(pin_right);
    lv_obj_add_style(s_pin_state_label, &style_text_muted, 0);
    lv_obj_set_style_text_font(s_pin_state_label, ui_font_get(UI_FONT_SIZE_18), 0);
    pin_refresh_settings_state();
    lv_obj_t *pin_btn = lv_button_create(pin_right);
    lv_obj_add_event_cb(pin_btn, cb_pin_change_btn, LV_EVENT_CLICKED, NULL);
    s_pin_change_btn_lbl = lv_label_create(pin_btn);
    lv_label_set_text(s_pin_change_btn_lbl, ui_str(STR_BTN_PIN_CHANGE));
    lv_obj_set_style_text_font(s_pin_change_btn_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 자동 잠금 행 — 화면 자동 꺼짐 행과 같은 구조, 선택 즉시 저장 */
    lv_obj_t *auto_lock_row = lv_obj_create(system_group_box);
    lv_obj_set_size(auto_lock_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(auto_lock_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(auto_lock_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(auto_lock_row, 0, 0);
    lv_obj_set_style_pad_hor(auto_lock_row, 12, 0);
    lv_obj_set_style_pad_ver(auto_lock_row, 0, 0);
    s_auto_lock_label = lv_label_create(auto_lock_row);
    lv_label_set_text(s_auto_lock_label, ui_str(STR_LABEL_AUTO_LOCK));
    lv_obj_set_style_text_font(s_auto_lock_label, ui_font_get(UI_FONT_SIZE_18), 0);
    s_auto_lock_dd = lv_dropdown_create(auto_lock_row);
    lv_obj_set_style_pad_ver(s_auto_lock_dd, 7, 0);
    lv_dropdown_set_options(s_auto_lock_dd, ui_str(STR_OPT_AUTO_LOCK_LIST));
    int lock_idx = find_value_index(s_auto_lock_values,
        sizeof(s_auto_lock_values) / sizeof(s_auto_lock_values[0]), device_config_get_auto_lock_min());
    lv_dropdown_set_selected(s_auto_lock_dd, (uint16_t)(lock_idx >= 0 ? lock_idx : 0));
    lv_obj_set_style_text_font(s_auto_lock_dd, ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_auto_lock_dd), ui_font_get(UI_FONT_SIZE_18), 0);
    lv_obj_add_event_cb(s_auto_lock_dd, cb_auto_lock_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* 2026-09-18(사용자 지시 — "로그를 시스템 판넬에... Log 공백 View 단추 형식으로") —
     * 예전엔 페이지 맨 끝에 눈에 덜 띄는 작은 버튼 하나였는데, 다른 시스템 행들과 동일한
     * [라벨][버튼] 구조로 통일. 진입 동작(팝업 안 콘텐츠 바꿔치기)은 그대로
     * cb_option_log_btn_tap 재사용 */
    lv_obj_t *log_row = lv_obj_create(system_group_box);
    lv_obj_set_size(log_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(log_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(log_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_border_width(log_row, 0, 0);
    lv_obj_set_style_pad_hor(log_row, 12, 0);
    lv_obj_set_style_pad_ver(log_row, 0, 0);

    lv_obj_t *log_label = lv_label_create(log_row);
    lv_label_set_text(log_label, ui_str(STR_TAB_LOG));
    lv_obj_set_style_text_font(log_label, ui_font_get(UI_FONT_SIZE_18), 0);

    lv_obj_t *log_view_btn = lv_button_create(create_row_right_cluster(log_row));
    lv_obj_add_event_cb(log_view_btn, cb_option_log_btn_tap, LV_EVENT_CLICKED, NULL);
    lv_obj_t *log_view_lbl = lv_label_create(log_view_btn);
    lv_label_set_text(log_view_lbl, ui_str(STR_BTN_VIEW));
    lv_obj_set_style_text_font(log_view_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 2026-09-07(탭→팝업 전환) — 설정탭 자신의 버튼들 폭 통일. s_action_btn_width는 이미
     * ui_init()에서 상황판 버튼 기준으로 정해져있음(재계산 없음, 그냥 적용만).
     * 2026-09-09(사용자 지적 — "세팅 단추를 누르면 콘이 죽어") — s_sens_measure_apply_btn은
     * 측정주기 위젯이 개별설정 팝업으로 옮겨가면서 여기서 더 이상 안 만들어짐(NULL) —
     * lv_obj_set_width(NULL, ...)가 태스크워치독 타임아웃(lvgl 태스크 무한루프로 보임)을
     * 일으켰음. 배열에서 제거.
     * 2026-09-18(같은 버그 재발 — 사용자 리포트 "5007 나오고 콘 죽었어") — 촬영주기/XCLK
     * 버튼도 같은 이유로 개별설정 팝업(카메라)으로 옮겨가면서 여기선 항상 NULL이 됨. 위와
     * 동일하게 배열에서 제거 — 두 버튼도 이제 개별설정 팝업 안에서 자연폭으로 그려짐 */
    lv_obj_t *option_action_buttons[] = {
        restart_btn, time_set_btn, log_view_btn, pin_btn,
    };
    lv_obj_update_layout(lv_screen_active());
    for (size_t i = 0; i < sizeof(option_action_buttons) / sizeof(option_action_buttons[0]); i++) {
        lv_obj_set_width(option_action_buttons[i], s_action_btn_width);
        lv_obj_center(lv_obj_get_child(option_action_buttons[i], 0));
    }

    /* 네트워크 행의 값+화살표 셀렉터(2026-08-29 설계, 2026-09-07 수정 — 사용자 지적:
     * "SSID> 표시가 버튼보다 커서 종속 드랍다운 위치가 이상해져") — 표준폭의 2배로 뒀던 걸
     * 다른 버튼들과 같은 표준폭 하나로 줄임 */
    lv_obj_set_width(s_network_find_btn, s_action_btn_width);

    size_t heap_after_option_tab = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG settings tab widget cost (net): internal %u -> %u (used %d bytes)",
             (unsigned)heap_before_option_tab, (unsigned)heap_after_option_tab,
             (int)heap_before_option_tab - (int)heap_after_option_tab);
}

static void cb_close_option_popup(lv_event_t *e)
{
    (void)e;
    if (s_log_tab_built) {
        /* 로그를 보고 있었으면 "뒤로가기"처럼 설정 콘텐츠로 되돌림 — 팝업 자체는 안 닫음 */
        teardown_log_tab();
        build_option_tab();
        lv_label_set_text(s_option_popup_title, ui_str(STR_TAB_OPTION));
        return;
    }
    teardown_option_tab();
    lv_obj_delete(s_option_popup);
    s_option_popup = NULL;
    s_option_content = NULL;
    s_option_popup_title = NULL;
    s_option_tab_built = false;
}

static void cb_settings_btn_tap(lv_event_t *e)
{
    (void)e;
    if (s_option_tab_built) return;  /* 이미 열려있음 */
    s_option_tab_built = true;

    s_option_popup = create_page_popup();
    add_page_popup_header(s_option_popup, ui_str(STR_TAB_OPTION), cb_close_option_popup, &s_option_popup_title);
    s_option_content = lv_obj_create(s_option_popup);
    lv_obj_set_size(s_option_content, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_flex_grow(s_option_content, 1);
    lv_obj_set_flex_flow(s_option_content, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(s_option_content, 0, 0);
    lv_obj_set_style_border_width(s_option_content, 0, 0);
    build_option_tab();
}

/* 설정 팝업 안 "로그" 버튼 — 같은 팝업 안에서 콘텐츠만 바꿔치기(설정 지우고 로그 지음) */
/* ════════════════════════════════════════════════════════════
 * 2026-10-28(사용자 설계 — 고정 자리) — 자리 목록 팝업(설정 > 센서·캠 자리). 줄 = 센서 하나(그 센서의 자리들) 또는 센서 없는 옛 자리.
 * 연결된 보드의 자리는 지우기 단추 없음(기기 팝업의 "완전히 지우기"로 — 연결된 채 자리만 지우면 다음 연결 때 바로 다시 생김)
 * ════════════════════════════════════════════════════════════ */
typedef struct {
    sreg_slot_row_t rows[SREG_MAX_SENSORS + SREG_MAX_SENSINGS];
    int             n;
    int             pick;
    char            text[200];
    char            row[160];
} slots_view_t;
static slots_view_t *s_slots = NULL;   /* PSRAM, 처음 쓸 때 */
static lv_obj_t *s_slots_popup = NULL;
static lv_obj_t *s_slots_list = NULL;

static bool slot_board_connected(const sreg_slot_row_t *r)
{
    return r->sensor && node_hub_get_conn_state(r->board) != HUB_CONN_STATE_WAITING;
}

/* "자리, 자리 (보드) - 연결됨" */
static void slot_row_text(const sreg_slot_row_t *r, char *out, size_t cap)
{
    size_t n = 0;
    out[0] = '\0';
    for (int k = 0; k < r->nsensing && n < cap; k++) {
        char sl[40];
        slot_label(r->sensing[k], sl, sizeof(sl));
        int w = snprintf(out + n, cap - n, "%s%s", k ? ", " : "", sl);
        if (w > 0) n += (size_t)w;
    }
    if (r->sensor && n < cap) {
        char bl[40];
        board_label(r->board, bl, sizeof(bl));
        int w = snprintf(out + n, cap - n, " (%s)", bl);
        if (w > 0) n += (size_t)w;
    }
    if (n < cap) snprintf(out + n, cap - n, " - %s", ui_str(slot_board_connected(r) ? STR_SLOT_LIVE : STR_SLOT_NOT_LIVE));
}

static void cb_slot_delete(lv_event_t *e);

static void slots_fill(void)
{
    if (!s_slots_list || !s_slots) return;
    lv_obj_clean(s_slots_list);
    s_slots->n = sreg_list_slots(s_slots->rows, (int)(sizeof(s_slots->rows) / sizeof(s_slots->rows[0])));
    if (s_slots->n == 0) {
        lv_obj_t *l = lv_label_create(s_slots_list);
        lv_label_set_text(l, ui_str(STR_SLOTS_EMPTY));
        lv_obj_set_style_text_font(l, ui_font_get(UI_FONT_SIZE_18), 0);
        return;
    }
    for (int i = 0; i < s_slots->n; i++) {
        const sreg_slot_row_t *r = &s_slots->rows[i];
        lv_obj_t *row = lv_obj_create(s_slots_list);
        lv_obj_set_size(row, LV_PCT(100), LV_SIZE_CONTENT);
        lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
        lv_obj_set_style_border_width(row, 0, 0);
        lv_obj_set_style_pad_hor(row, 12, 0);
        lv_obj_set_style_pad_ver(row, 4, 0);
        slot_row_text(r, s_slots->text, sizeof(s_slots->text));
        lv_obj_t *l = lv_label_create(row);
        lv_label_set_text(l, s_slots->text);
        lv_obj_set_flex_grow(l, 1);
        lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_font(l, ui_font_get(UI_FONT_SIZE_18), 0);
        if (slot_board_connected(r)) continue;
        lv_obj_t *b = lv_button_create(row);
        lv_obj_set_style_bg_color(b, lv_palette_main(LV_PALETTE_RED), 0);
        lv_obj_add_event_cb(b, cb_slot_delete, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_t *bl = lv_label_create(b);
        lv_label_set_text(bl, ui_str(STR_BTN_DELETE));
        lv_obj_set_style_text_font(bl, ui_font_get(UI_FONT_SIZE_18), 0);
    }
}

static void cb_slot_delete_yes(void *ctx)
{
    (void)ctx;
    if (!s_slots || s_slots->pick < 0 || s_slots->pick >= s_slots->n) return;
    node_hub_forget_slot_row(&s_slots->rows[s_slots->pick]);
    slots_fill();
}

static void cb_slot_delete(lv_event_t *e)
{
    int i = (int)(intptr_t)lv_event_get_user_data(e);
    if (!s_slots || i < 0 || i >= s_slots->n) return;
    s_slots->pick = i;
    slot_row_text(&s_slots->rows[i], s_slots->row, sizeof(s_slots->row));
    snprintf(s_slots->text, sizeof(s_slots->text), ui_str(STR_MSG_FORGET_CONFIRM_FMT), s_slots->row);
    show_confirm_popup(s_slots->text, MODAL_KIND_WARNING, cb_slot_delete_yes, NULL);
}

static void cb_slots_close(lv_event_t *e)
{
    (void)e;
    if (s_slots_popup) lv_obj_delete(s_slots_popup);
    s_slots_popup = NULL;
    s_slots_list = NULL;
}

static void cb_option_slots_btn_tap(lv_event_t *e)
{
    (void)e;
    if (s_slots_popup) return;
    if (!s_slots) s_slots = heap_caps_calloc(1, sizeof(*s_slots), MALLOC_CAP_SPIRAM);
    if (!s_slots) return;
    s_slots_popup = create_page_popup();
    add_page_popup_header(s_slots_popup, ui_str(STR_TITLE_SLOTS), cb_slots_close, NULL);
    s_slots_list = lv_obj_create(s_slots_popup);
    lv_obj_set_width(s_slots_list, LV_PCT(100));
    lv_obj_set_flex_grow(s_slots_list, 1);
    lv_obj_set_flex_flow(s_slots_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_border_width(s_slots_list, 0, 0);
    lv_obj_set_style_pad_row(s_slots_list, 4, 0);
    slots_fill();
}

static void cb_option_log_btn_tap(lv_event_t *e)
{
    (void)e;
    teardown_option_tab();
    build_log_tab();
    lv_label_set_text(s_option_popup_title, ui_str(STR_TAB_LOG));
}

/* 2026-09-08(재설계) — 로그 콘텐츠 지움(s_option_content 안 자식들 — 설정 팝업과 같은
 * 컨테이너를 공유하므로 팝업 자체는 안 건드림) */
static void teardown_log_tab(void)
{
    size_t heap_before_close = MEMDIAG_HEAP();
    if (s_dev_panel_timer) { lv_timer_delete(s_dev_panel_timer); s_dev_panel_timer = NULL; }
    if (s_log_box_timer) { lv_timer_delete(s_log_box_timer); s_log_box_timer = NULL; }
    lv_obj_clean(s_option_content);
    s_log_tab_built = false;
    size_t heap_after_close = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG log tab leave: internal %u -> %u (freed %d bytes)",
             (unsigned)heap_before_close, (unsigned)heap_after_close,
             (int)heap_after_close - (int)heap_before_close);
    s_log_panel_title = NULL;
    s_log_container = NULL;
    s_log_label = NULL;
    s_dev_panel_title = NULL;
    s_dev_log_pause_btn = NULL;
    s_dev_log_pause_lbl = NULL;
    s_dev_list = NULL;
    s_dev_log_label = NULL;
    s_dev_save_dd = NULL;
    s_dev_tag_dd = NULL;
    memset(s_dev_lvl_cb, 0, sizeof(s_dev_lvl_cb));
    s_dev_log_paused = false;
}

/* 2026-09-08(사용자 재설계) — s_log_tab_page(부팅 시 이미 만들어진 빈 탭) 안에 내용을 지음 */
static void build_log_tab(void)
{
    s_log_tab_built = true;

    size_t heap_before_log_tab = MEMDIAG_HEAP();

    /* 2026-09-08(재설계) — 설정 팝업 안 콘텐츠 바꿔치기로 진입(cb_option_log_btn_tap).
     * 기존 통계탭에 있던 일반로그+전력로그 판넬을 그대로 옮김(위젯 생성 코드 자체는
     * 무변경, 부모만 s_option_content로 교체) */
    lv_obj_t *log_page = s_option_content;
    lv_obj_set_style_pad_hor(log_page, 4, 0);
    lv_obj_set_style_pad_bottom(log_page, 4, 0);
    lv_obj_set_style_pad_row(log_page, 4, 0);
    lv_obj_set_style_bg_color(log_page, lv_palette_lighten(LV_PALETTE_GREY, 2), 0);
    lv_obj_set_style_bg_opa(log_page, LV_OPA_COVER, 0);

    /* 2026-08-11, 사용자 지시 — 일반로그/전력로그 위아래 순서 맞바꿈(일반로그가 위, 전력로그가
     * 아래). 두 블록 내용 자체는 그대로, log_page에 자식으로 추가되는 순서만 바뀜(LVGL
     * flex-column은 생성 순서대로 위→아래 배치) */
    lv_obj_t *log_box = lv_obj_create(log_page);
    /* 2026-08-11, 사용자 지시 — "전력, 일반 모두 320 픽셀로 맞춰": power_box와 동일하게
     * 고정 320px(전에 flex_grow로 남는 ~73px만 나눠 갖던 걸 여기서 되돌림). power_box(320)
     * + log_box(320) 합이 실제 콘텐츠 영역(~393px)보다 커지므로 log_page 자체가 정상적으로
     * overflow해서 스크롤이 필요해짐 — 이게 의도(사용자: "스크롤 하겠다는 거니까, 화면
     * 크기에 맞추면 안되지") — power_title_row/log_title_row가 그 바깥 스크롤을 잡는
     * 고정 영역 역할 */
    lv_obj_set_size(log_box, LV_PCT(100), 320);
    lv_obj_set_flex_flow(log_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(log_box, 6, 0);

    lv_obj_t *log_title_row = lv_obj_create(log_box);
    lv_obj_set_size(log_title_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(log_title_row, 0, 0);
    lv_obj_set_style_pad_all(log_title_row, 0, 0);
    lv_obj_set_flex_flow(log_title_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(log_title_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_log_panel_title = lv_label_create(log_title_row);
    lv_label_set_text(s_log_panel_title, ui_str(STR_PANEL_GENERAL_LOG));
    lv_obj_set_style_text_font(s_log_panel_title, ui_font_get(UI_FONT_SIZE_18), 0);

    s_log_container = lv_obj_create(log_box);
    lv_obj_set_size(s_log_container, LV_PCT(100), 0);
    lv_obj_set_flex_grow(s_log_container, 1);
    lv_obj_set_scroll_dir(s_log_container, LV_DIR_VER);
    lv_obj_set_style_border_width(s_log_container, 0, 0);
    lv_obj_set_style_pad_all(s_log_container, 6, 0);

    s_log_label = lv_label_create(s_log_container);
    /* 2026-08-22, 사용자 지시 — 로그를 전부 영문으로 바꾸고 폭 넘는 줄은 우리가 직접
     * "..."로 잘라서 넣으므로(trim_multiline_to_width) WRAP의 비싼 매 렌더 재계산이
     * 필요 없음 → CLIP(단순 커팅, 실제로 걸릴 일은 없음). 폰트도 커스텀 TTF 대신
     * 빠른 내장 비트맵 폰트(Montserrat 18pt, 전력로그와 통일 — 20pt는 한 줄에 너무 적게
     * 들어가 트림 "..."이 자주 남아서 18pt로 축소, 2026-08-22 사용자 지시)로 교체 */
    lv_label_set_long_mode(s_log_label, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(s_log_label, LV_PCT(100));
    lv_obj_set_style_text_font(s_log_label, &lv_font_montserrat_18, 0);
    lv_label_set_text(s_log_label, "");
    lv_obj_add_flag(s_log_label, LV_OBJ_FLAG_CLICKABLE);  /* 2026-09-27 — 줄 탭 → 원문 토스트 */
    lv_obj_add_event_cb(s_log_label, cb_log_label_tap, LV_EVENT_CLICKED, NULL);

    s_log_box_timer = lv_timer_create(refresh_log_box_md, 500, NULL);

    /* 2026-09-27(사용자 설계 — 로그 정리) — 개발 로그 판넬(예전 전력 로그 자리, 같은 크기) */
    lv_obj_t *dev_box = lv_obj_create(log_page);
    lv_obj_set_size(dev_box, LV_PCT(100), 320);
    lv_obj_set_flex_flow(dev_box, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_style_pad_all(dev_box, 6, 0);
    lv_obj_set_style_pad_row(dev_box, 4, 0);

    /* 제목 + 일시멈춤 한 행 — 스크롤 컨테이너 밖 고정 영역이라 여기를 잡고 끌면 바깥 페이지가 스크롤됨(2026-08-11) */
    lv_obj_t *dev_title_row = lv_obj_create(dev_box);
    lv_obj_set_size(dev_title_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(dev_title_row, 0, 0);
    lv_obj_set_style_pad_all(dev_title_row, 0, 0);
    lv_obj_set_flex_flow(dev_title_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(dev_title_row, LV_FLEX_ALIGN_SPACE_BETWEEN, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_dev_panel_title = lv_label_create(dev_title_row);
    lv_label_set_text(s_dev_panel_title, ui_str(STR_PANEL_DEV_LOG));
    lv_obj_set_style_text_font(s_dev_panel_title, ui_font_get(UI_FONT_SIZE_18), 0);

    s_dev_log_pause_btn = lv_button_create(dev_title_row);
    lv_obj_add_event_cb(s_dev_log_pause_btn, cb_dev_log_pause_toggle, LV_EVENT_CLICKED, NULL);
    s_dev_log_pause_lbl = lv_label_create(s_dev_log_pause_btn);
    lv_label_set_text(s_dev_log_pause_lbl, ui_str(STR_BTN_PAUSE));
    lv_obj_set_style_text_font(s_dev_log_pause_lbl, ui_font_get(UI_FONT_SIZE_18), 0);

    /* 조절 줄: [Save 문턱▼] [E][W][I][D] [태그▼] */
    lv_obj_t *dev_ctrl_row = lv_obj_create(dev_box);
    lv_obj_set_size(dev_ctrl_row, LV_PCT(100), LV_SIZE_CONTENT);
    lv_obj_set_style_border_width(dev_ctrl_row, 0, 0);
    lv_obj_set_style_pad_all(dev_ctrl_row, 0, 0);
    lv_obj_set_style_pad_column(dev_ctrl_row, 10, 0);
    lv_obj_set_flex_flow(dev_ctrl_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(dev_ctrl_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *save_lbl = lv_label_create(dev_ctrl_row);
    lv_label_set_text(save_lbl, "Save");
    lv_obj_set_style_text_font(save_lbl, &lv_font_montserrat_18, 0);
    s_dev_save_dd = lv_dropdown_create(dev_ctrl_row);
    lv_dropdown_set_options(s_dev_save_dd, "E\nW\nI\nD");
    lv_dropdown_set_selected(s_dev_save_dd, (uint16_t)(dev_log_get_save_level() - DEV_LOG_LVL_E));
    lv_obj_set_width(s_dev_save_dd, 70);
    lv_obj_set_style_pad_ver(s_dev_save_dd, 7, 0);
    lv_obj_set_style_text_font(s_dev_save_dd, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_dev_save_dd), &lv_font_montserrat_18, 0);
    lv_obj_add_event_cb(s_dev_save_dd, cb_dev_save_changed, LV_EVENT_VALUE_CHANGED, NULL);

    static const char *const lvl_names[] = { "", "E", "W", "I", "D" };
    uint8_t view = dev_log_get_view_mask();
    for (int l = DEV_LOG_LVL_E; l <= DEV_LOG_LVL_D; l++) {
        s_dev_lvl_cb[l] = lv_checkbox_create(dev_ctrl_row);
        lv_checkbox_set_text(s_dev_lvl_cb[l], lvl_names[l]);
        lv_obj_set_style_text_font(s_dev_lvl_cb[l], &lv_font_montserrat_18, 0);
        if (view & DEV_LOG_MASK(l)) lv_obj_add_state(s_dev_lvl_cb[l], LV_STATE_CHECKED);
        lv_obj_add_event_cb(s_dev_lvl_cb[l], cb_dev_lvl_cb_changed, LV_EVENT_VALUE_CHANGED, NULL);
    }
    update_dev_lvl_cb_enabled();

    s_dev_tag_dd = lv_dropdown_create(dev_ctrl_row);
    {
        char opts[96] = "";
        for (int i = 0; i < DEV_LOG_TAG_COUNT; i++) {
            if (i) strlcat(opts, "\n", sizeof(opts));
            strlcat(opts, DEV_LOG_TAGS[i], sizeof(opts));
        }
        lv_dropdown_set_options(s_dev_tag_dd, opts);
    }
    lv_dropdown_set_selected(s_dev_tag_dd, dev_log_get_tag_filter());
    lv_obj_set_width(s_dev_tag_dd, 110);  /* 가장 긴 "PHOTO"/"RELAY"/"Other" + 화살표 */
    lv_obj_set_style_pad_ver(s_dev_tag_dd, 7, 0);
    lv_obj_set_style_text_font(s_dev_tag_dd, &lv_font_montserrat_18, 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(s_dev_tag_dd), &lv_font_montserrat_18, 0);
    lv_obj_add_event_cb(s_dev_tag_dd, cb_dev_tag_changed, LV_EVENT_VALUE_CHANGED, NULL);

    /* s_log_container와 동일 구조 — 스크롤 컨테이너 + 라벨 하나, 텍스트를 통째로 갈아끼우고 맨 아래로 */
    s_dev_list = lv_obj_create(dev_box);
    lv_obj_set_size(s_dev_list, LV_PCT(100), 0);
    lv_obj_set_flex_grow(s_dev_list, 1);
    lv_obj_set_scroll_dir(s_dev_list, LV_DIR_VER);
    lv_obj_set_style_border_width(s_dev_list, 0, 0);
    lv_obj_set_style_bg_opa(s_dev_list, LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(s_dev_list, 6, 0);

    s_dev_log_label = lv_label_create(s_dev_list);
    lv_label_set_long_mode(s_dev_log_label, LV_LABEL_LONG_CLIP);  /* 폭은 우리가 "..."로 자름(일반 로그와 동일) */
    lv_obj_set_width(s_dev_log_label, LV_PCT(100));
    lv_obj_set_style_text_font(s_dev_log_label, &lv_font_montserrat_18, 0);
    lv_label_set_text(s_dev_log_label, "");
    lv_obj_add_flag(s_dev_log_label, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_dev_log_label, cb_dev_log_label_tap, LV_EVENT_CLICKED, NULL);

    s_dev_log_last_seq = UINT32_MAX;
    s_dev_panel_timer = lv_timer_create(refresh_dev_panel, 500, NULL);

    size_t heap_after_log_tab = MEMDIAG_HEAP();
    ESP_LOGD(TAG, "MEMDIAG log tab widget cost (net): internal %u -> %u (used %d bytes)",
             (unsigned)heap_before_log_tab, (unsigned)heap_after_log_tab,
             (int)heap_before_log_tab - (int)heap_after_log_tab);
}

/* ════════════════════════════════════════════════════════════
 * 2026-10-03(할 일 AD) — 웹 설정 변경 실행기(파일 끝: 릴레이 표·함수 뒤에 있어야 함)
 * ════════════════════════════════════════════════════════════ */
/* ── 웹 설정 변경 실행기 ── */
typedef struct {
    ui_web_op_t op;
    SemaphoreHandle_t done_sem;
    bool result;
    bool done;
    bool abandoned;   /* 요청한 쪽이 시간 넘어 떠남 — 실행한 쪽이 정리 */
} web_op_job_t;
static portMUX_TYPE s_web_op_lock = portMUX_INITIALIZER_UNLOCKED;

static bool value_in(const uint32_t *vals, size_t n, uint32_t v)
{
    for (size_t i = 0; i < n; i++) if (vals[i] == v) return true;
    return false;
}

static bool web_relay_apply(int idx, const ui_web_relay_choices_t *in);

/* LVGL 태스크에서 — 콘 화면 콜백(cb_cam_capture_changed 등)과 같은 모델 함수를 부름 */
/* 2026-10-05 — 웹 재시작: 바로 esp_restart()하면 "됐음" 응답이 못 나감 → 1초 뒤 */
static void web_restart_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

static void web_restart_later(void)
{
    static esp_timer_handle_t s_t = NULL;
    if (!s_t) {
        const esp_timer_create_args_t a = { .callback = web_restart_cb, .name = "web_restart" };
        if (esp_timer_create(&a, &s_t) != ESP_OK) { esp_restart(); return; }
    }
    esp_timer_start_once(s_t, 1000 * 1000);
}

static bool web_op_execute(const ui_web_op_t *op)
{
    switch (op->type) {
        case UI_WEB_OP_ALIAS:
            device_config_set_alias(op->mac, op->text);
            s_dash_count_prev = -1;  /* 주화면 행 다시 그림(cb_device_alias_apply_clicked와 같음) */
            return true;
        case UI_WEB_OP_SENS_INTERVAL:
            if (!value_in(s_sens_measure_interval_values, sizeof(s_sens_measure_interval_values) / sizeof(s_sens_measure_interval_values[0]), op->value)) return false;
            node_hub_apply_sens_sample_interval_sec(op->mac, op->value);
            ui_log_add("Measure period saved (web) - applied on next Sens wake");
            return true;
        case UI_WEB_OP_CAM_CAPTURE:
            if (!value_in(s_capture_interval_values, sizeof(s_capture_interval_values) / sizeof(s_capture_interval_values[0]), op->value)) return false;
            node_hub_apply_cam_capture_interval_sec(op->mac, op->value);
            ui_log_add("Capture interval saved (web) - applied on next CAM wake");
            return true;
        case UI_WEB_OP_CAM_AUTO_IMAGE:   /* cb_cam_auto_img_changed와 같음 */
            node_hub_apply_cam_auto_image(op->mac, op->value != 0);
            ui_log_add("Auto exposure/color saved (web) - applied on next CAM wake");
            return true;
        case UI_WEB_OP_CAM_MANUAL_IMAGE: {   /* text = 레지스터 값 5개 "노출,게인,R,G,B"(device_config 단위) */
            uint16_t v[DEVICE_CONFIG_MAN_COUNT];
            unsigned long t[DEVICE_CONFIG_MAN_COUNT];
            if (sscanf(op->text, "%lu,%lu,%lu,%lu,%lu", &t[0], &t[1], &t[2], &t[3], &t[4]) != DEVICE_CONFIG_MAN_COUNT) return false;
            if (t[0] < 1 || t[0] > 65535 || t[1] < 16 || t[1] > 1023) return false;
            for (int k = 2; k < DEVICE_CONFIG_MAN_COUNT; k++) if (t[k] < 1 || t[k] > 4095) return false;
            for (int k = 0; k < DEVICE_CONFIG_MAN_COUNT; k++) v[k] = (uint16_t)t[k];
            node_hub_apply_cam_manual_image(op->mac, v);
            ui_log_add("Manual exposure/color values saved (web) - applied on next CAM wake");
            return true;
        }
        case UI_WEB_OP_CAM_XCLK:
            if (!value_in(s_xclk_values, sizeof(s_xclk_values) / sizeof(s_xclk_values[0]), op->value)) return false;
            node_hub_apply_cam_xclk_mhz(op->mac, (uint8_t)op->value);
            ui_log_add("XCLK saved (web) - applied on next CAM wake");
            return true;

        case UI_WEB_OP_SENS_CALIB_RESET:   /* cb_sens_calib_reset_confirm과 같은 명령 */
            if (sens_kind_store_get(op->mac) != SENSOR_KIND_SCD41) return false;
            node_hub_sens_calib_reset(op->mac);
            return true;
        case UI_WEB_OP_CAM_LIGHT: {
            /* cb_cam_light_test_switch와 같은 명령 */
            esp_now_cam_light_t msg = { .version = ESP_NOW_LINK_VERSION, .msg_type = ESP_NOW_MSG_CAM_LIGHT_SET, .on = op->value ? 1 : 0 };
            static const uint8_t s_light_ack_types[] = { ESP_NOW_MSG_CAM_LIGHT_ACK };
            node_hub_set_cam_light(op->mac, op->value != 0);   /* 2026-10-20 */
            node_hub_queue_action(op->mac, &msg, sizeof(msg), s_light_ack_types, 1, 500, 3, "Cam light");
            return true;
        }
        case UI_WEB_OP_UNPAIR:
            node_hub_unpair(op->mac);
            if (s_device_popup && memcmp(s_device_popup_node.mac, op->mac, 6) == 0) teardown_device_popup();
            if (s_relay_popup && s_relay_popup_idx >= 0 && power_relay_remote_of(op->mac) == s_relay_popup_idx) teardown_relay_popup();   /* 11-18 — 원격 자리 */
            return true;
        case UI_WEB_OP_RELAY_ALIAS: {
            if (op->idx < 0 || op->idx >= POWER_RELAY_COUNT) return false;
            power_relay_config_t cfg = *power_relay_get_config(op->idx);   /* cb_relay_alias_apply_clicked와 같음 */
            snprintf(cfg.alias, sizeof(cfg.alias), "%s", op->text);
            power_relay_set_config(op->idx, &cfg);
            return true;
        }
        case UI_WEB_OP_RELAY_APPLY:
            return web_relay_apply(op->idx, &op->relay);
        case UI_WEB_OP_RELAY_OVERRIDE:
            if (op->idx < 0 || op->idx >= POWER_RELAY_COUNT) return false;
            if (op->value2 && !value_in(s_manual_release_values, sizeof(s_manual_release_values) / sizeof(s_manual_release_values[0]), op->value2)) return false;
            power_relay_set_manual_release(op->idx, op->value2);   /* 2026-10-09 — 자동 해제(0 = 끝없음) */
            relay_apply_override(op->idx, op->value != 0);   /* 전원 아이콘 확인 팝업 Yes와 같음 */
            return true;
        case UI_WEB_OP_PHOTO_DELETE:     /* cb_photo_delete_confirm과 같음 */
            return photo_storage_delete(op->mac, op->kind, op->seq);
        case UI_WEB_OP_PHOTO_DELETE_ALL: /* cb_delete_all_confirmed와 같음 */
            photo_storage_delete_all(op->mac);
            return true;
        case UI_WEB_OP_CAPTURE:          /* cb_capture_now와 같음 — 연결된 캠이면(10-05 — 잠들었으면 깨어날 때 촬영) */
            if (node_hub_get_conn_state(op->mac) == HUB_CONN_STATE_WAITING) return false;
            photo_rx_capture_now(op->mac);
            return true;
        case UI_WEB_OP_STATS_DELETE_ALL:  /* cb_delete_stats_confirmed와 같음 */
            stats_store_delete_all();
            s_stats_page_index = 0;
            return true;
        case UI_WEB_OP_AUTO_NEW:          /* cb_auto_connect_new_changed와 같음(이전 연결 강제는 화면 표시만 — 웹이 그림) */
            device_config_set_auto_connect_new(op->value != 0);
            return true;
        case UI_WEB_OP_AUTO_KNOWN:        /* cb_auto_connect_known_changed */
            device_config_set_auto_connect_known(op->value != 0);
            return true;
        case UI_WEB_OP_RESP_INTERVAL:     /* cb_response_interval_changed */
            if (!value_in(s_response_interval_values, sizeof(s_response_interval_values) / sizeof(s_response_interval_values[0]), op->value)) return false;
            node_hub_apply_response_interval_sec(op->value);
            ui_log_add("Response interval saved (web) - applied on next CAM wake");
            return true;
        case UI_WEB_OP_ADAPTIVE:          /* cb_adaptive_response_changed */
            if (!value_in(s_adaptive_response_values, sizeof(s_adaptive_response_values) / sizeof(s_adaptive_response_values[0]), op->value)) return false;
            device_config_set_adaptive_response_sec(op->value);
            return true;
        case UI_WEB_OP_DEV_SAVE:          /* cb_dev_save_changed */
            if (op->value < DEV_LOG_LVL_E || op->value > DEV_LOG_LVL_D) return false;
            dev_log_set_save_level((uint8_t)op->value);
            return true;
        case UI_WEB_OP_DEV_VIEW_MASK:     /* cb_dev_lvl_cb_changed */
            dev_log_set_view_mask((uint8_t)(op->value & (DEV_LOG_MASK(DEV_LOG_LVL_E) | DEV_LOG_MASK(DEV_LOG_LVL_W) |
                                                         DEV_LOG_MASK(DEV_LOG_LVL_I) | DEV_LOG_MASK(DEV_LOG_LVL_D))));
            return true;
        case UI_WEB_OP_DEV_TAG:           /* cb_dev_tag_changed */
            if (op->value >= DEV_LOG_TAG_COUNT) return false;
            dev_log_set_tag_filter((uint8_t)op->value);
            return true;
        case UI_WEB_OP_SET_TIME: {        /* cb_settime_confirm과 같음(초까지 — 휴대폰 시각 맞추기) */
            int y, mo, d, h, mi, sec;
            if (sscanf(op->text, "%d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &sec) != 6) return false;
            if (y < 2020 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59 || sec < 0 || sec > 59) return false;
            esp_err_t err = rtc_sync_set_datetime(y, mo, d, h, mi, sec);
            if (err != ESP_OK) {
                ui_log_add_err(UI_ERR_RTC_SET_FAILED, "RTC time set failed: %s", esp_err_to_name(err));
                return false;
            }
            refresh_clock(NULL);
            return true;
        }
        case UI_WEB_OP_RESTART:           /* cb_restart_confirmed — 웹 응답이 나간 뒤에 재시작 */
            web_restart_later();
            return true;
        case UI_WEB_OP_ERR_CLEAR:         /* cb_dismiss_error_row / cb_dismiss_warn_row */
            if (op->kind == 'w') {
                ui_log_clear_one_warn((int)op->value);
            } else {
                if (op->value == UI_ERR_SD_MOUNT_FAILED || op->value == UI_ERR_SD_IO_FAIL) return false;  /* 검증 후에만(해결) */
                ui_log_clear_one_error((int)op->value);
            }
            sync_error_warn_active_from_history();
            return true;
        case UI_WEB_OP_SD_RECONNECT: {    /* cb_sd_reconnect_tap */
            bool ok = (sd_storage_reconnect() == ESP_OK) && sd_verify_healthy();
            if (ok) clear_sd_io_fail();
            refresh_storage_status_label();
            return ok;
        }
        case UI_WEB_OP_SD_EJECT: {        /* 2026-10-23 — cb_sd_eject_confirmed(확인은 부른 쪽에서) */
            bool ok = sd_storage_eject() == ESP_OK;
            sd_eject_icon_update();
            refresh_storage_status_label();
            return ok;
        }
        case UI_WEB_OP_SD_FORMAT: {       /* cb_sd_format_confirmed(확인은 웹에서) */
            bool ok = (sd_storage_format() == ESP_OK) && sd_verify_healthy();
            if (ok) { clear_sd_io_fail(); clear_sd_vol_warns_if_dual(); }
            refresh_storage_status_label();
            return ok;
        }
        default:
            return false;
    }
}

/* 웹 릴레이 본 Apply — cb_relay_apply_clicked와 같은 순서: 선택값 → 설정(relay_apply_choices, 콘과 공용), 센서 사양 범위로
 * 값·오차를 자른 뒤(relay_clamp_center_margin_to_spec과 같은 규칙) 다시 계산, configured = true, 저장 */
static bool web_relay_apply(int idx, const ui_web_relay_choices_t *in)
{
    if (idx < 0 || idx >= POWER_RELAY_COUNT) return false;
    bool chan_ok = false;
    for (size_t i = 0; i < sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0]); i++) {
        if (s_relay_chan_type_values[i] == in->chan_type) chan_ok = true;
    }
    if (!chan_ok || in->source_kind > POWER_SRC_SINGLE_DEVICE || in->group_choice > 2 || in->stat > POWER_STAT_MIN) return false;
    if (in->trend_samples && !value_in(s_relay_trend_sample_values, sizeof(s_relay_trend_sample_values) / sizeof(s_relay_trend_sample_values[0]), in->trend_samples)) return false;
    if (in->min_hold_sec && !value_in(s_relay_min_hold_values, sizeof(s_relay_min_hold_values) / sizeof(s_relay_min_hold_values[0]), in->min_hold_sec)) return false;
    ui_web_relay_choices_t c = *in;
    power_relay_config_t cfg = *power_relay_get_config(idx);
    /* 2026-11-12(사용자 설계) — 콘 팝업 Apply와 같은 규칙: 강제(상태 위에 얹힘)와 방식(미설정/타이머/센서)을 따로, 한 번에 적용.
     * 순서는 예전과 같음(타이머 → 자동 해제 → 설정) */
    if (c.manual_override && c.manual_release_sec &&
        !value_in(s_manual_release_values, sizeof(s_manual_release_values) / sizeof(s_manual_release_values[0]), c.manual_release_sec)) return false;
    power_relay_timer_t t = *power_relay_get_timer(idx);
    if (c.active && c.timer_mode) {
        const power_relay_timer_t *w = &c.timer;
        if (w->on_sec > 86399 || w->off_sec > 86399 || w->night_on_sec > 86399 || w->night_off_sec > 86399 ||
            w->day_start_min > 1439 || w->night_start_min > 1439) return false;
        t.on_sec = w->on_sec; t.off_sec = w->off_sec; t.day_night = w->day_night;
        t.day_start_min = w->day_start_min; t.night_start_min = w->night_start_min;
        t.night_on_sec = w->night_on_sec; t.night_off_sec = w->night_off_sec;
    }
    if (c.active) t.timer_mode = c.timer_mode;   /* 미설정이면 마지막 방식(타이머 여부)은 그대로 — 다시 고를 때 그대로 */
    power_relay_set_timer(idx, &t);
    /* 자동 해제 시각은 강제를 새로 걸거나 켬/끔·자동 해제를 바꿨을 때만 다시 잼(콘 cb_relay_apply_clicked와 같음) */
    if (c.manual_override &&
        (!cfg.manual_override || cfg.manual_override_on != c.manual_on || t.manual_release_sec != c.manual_release_sec)) {
        power_relay_set_manual_release(idx, c.manual_release_sec);
    }
    if (c.manual_override) cfg.manual_override_on = c.manual_on;
    cfg.manual_override = c.manual_override;
    cfg.active = c.active;
    if (!c.active || c.timer_mode) {   /* 미설정·타이머 — 센서 조건 칸은 그대로 */
        power_relay_set_config(idx, &cfg);
        return true;
    }
    relay_apply_choices(&cfg, &c);
    relay_roller_spec_t spec = relay_roller_spec_for_channel(cfg.chan_type, cfg.precise);
    bool clamped = false;
    if (c.center > spec.max_v) { c.center = spec.max_v; clamped = true; }
    if (c.center < spec.min_v) { c.center = spec.min_v; clamped = true; }
    float margin_max = relay_margin_max_for_channel(cfg.chan_type, cfg.precise);
    if (c.margin > margin_max) { c.margin = margin_max; clamped = true; }
    if (clamped) relay_apply_choices(&cfg, &c);
    cfg.configured = true;
    power_relay_set_config(idx, &cfg);
    return true;
}

static void web_op_trampoline(void *arg)
{
    web_op_job_t *job = (web_op_job_t *)arg;
    bool r = web_op_execute(&job->op);
    taskENTER_CRITICAL(&s_web_op_lock);
    bool abandoned = job->abandoned;
    if (!abandoned) { job->result = r; job->done = true; }
    taskEXIT_CRITICAL(&s_web_op_lock);
    if (abandoned) {
        vSemaphoreDelete(job->done_sem);
        heap_caps_free(job);
    } else {
        xSemaphoreGive(job->done_sem);
    }
}

bool ui_main_run_web_op(const ui_web_op_t *op, uint32_t timeout_ms)
{
    web_op_job_t *job = heap_caps_calloc(1, sizeof(*job), MALLOC_CAP_SPIRAM);
    if (!job) return false;
    job->op = *op;
    job->op.text[sizeof(job->op.text) - 1] = '\0';
    job->done_sem = xSemaphoreCreateBinary();
    if (!job->done_sem) { heap_caps_free(job); return false; }
    if (esp_lv_adapter_lock(-1) != ESP_OK) { vSemaphoreDelete(job->done_sem); heap_caps_free(job); return false; }
    lv_async_call(web_op_trampoline, job);
    esp_lv_adapter_unlock();
    bool got = xSemaphoreTake(job->done_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
    taskENTER_CRITICAL(&s_web_op_lock);
    bool done = job->done;
    if (!done) job->abandoned = true;   /* 실행 쪽이 나중에 정리 */
    bool result = job->result;
    taskEXIT_CRITICAL(&s_web_op_lock);
    if (!done) return false;
    (void)got;
    vSemaphoreDelete(job->done_sem);
    heap_caps_free(job);
    return result;
}

int ui_main_get_option_values(int which, const uint32_t **out)
{
    switch (which) {
        case 0: *out = s_sens_measure_interval_values; return (int)(sizeof(s_sens_measure_interval_values) / sizeof(s_sens_measure_interval_values[0]));
        case 1: *out = s_capture_interval_values;      return (int)(sizeof(s_capture_interval_values) / sizeof(s_capture_interval_values[0]));
        case 7: *out = s_manual_release_values; return (int)(sizeof(s_manual_release_values) / sizeof(s_manual_release_values[0]));  /* 2026-10-09 */
        case 2: *out = s_xclk_values;                  return (int)(sizeof(s_xclk_values) / sizeof(s_xclk_values[0]));
        case 3: *out = s_relay_trend_sample_values;    return (int)(sizeof(s_relay_trend_sample_values) / sizeof(s_relay_trend_sample_values[0]));
        case 4: *out = s_relay_min_hold_values;        return (int)(sizeof(s_relay_min_hold_values) / sizeof(s_relay_min_hold_values[0]));
        case 5: *out = s_response_interval_values;     return (int)(sizeof(s_response_interval_values) / sizeof(s_response_interval_values[0]));
        case 6: *out = s_adaptive_response_values;     return (int)(sizeof(s_adaptive_response_values) / sizeof(s_adaptive_response_values[0]));
        default: *out = NULL; return 0;
    }
}


void ui_main_relay_defaults(uint8_t chan, float *center, float *margin)
{
    relay_default_center_margin_for_channel((sensor_channel_type_t)chan, center, margin);
}

void ui_main_relay_spec(uint8_t chan, bool precise, float *min_v, float *max_v, float *step, int *decimals, float *margin_max)
{
    relay_roller_spec_t sp = relay_roller_spec_for_channel((sensor_channel_type_t)chan, precise);
    *min_v = sp.min_v; *max_v = sp.max_v; *step = sp.step; *decimals = sp.decimals;
    *margin_max = relay_margin_max_for_channel((sensor_channel_type_t)chan, precise);
}

int ui_main_relay_chan_list(uint8_t *out, int cap)
{
    int n = 0;
    for (size_t i = 0; i < sizeof(s_relay_chan_type_values) / sizeof(s_relay_chan_type_values[0]) && n < cap; i++) {
        out[n++] = (uint8_t)s_relay_chan_type_values[i];
    }
    return n;
}

/* 2026-10-03(할 일 AD — 웹 통계) — 콘 통계 팝업과 같은 계산을 웹 요청 태스크에서. 창·사슬 버퍼는 콘 화면과 따로(PSRAM, 1회 할당,
 * httpd는 태스크 하나라 요청이 겹치지 않음) */
_Static_assert(UI_STATS_MAX_SLOTS == STATS_GRAPH_SERIES_COUNT, "web stats slot count");
_Static_assert(UI_STATS_POINTS == STATS_GRAPH_POINT_COUNT, "web stats point count");

/* 2026-10-05(웹 에러·경고 목록) — 콘 목록 팝업과 같은 이력(ui_log)을 그대로 */
int ui_main_get_error_codes(int *out, int cap)
{
    return ui_log_get_error_history(out, cap);
}

int ui_main_get_warn_codes(int *out, int cap)
{
    return ui_log_get_warn_history(out, cap);
}

bool ui_main_stats_graph(uint8_t scale, uint32_t offset, const ui_stats_view_t *view, ui_stats_graph_t *out)
{
    if (!out || !view || scale >= STATS_SCALE_COUNT) return false;
    /* 2026-11-14(사용자 설계) — 콘 화면과 같은 보기 계산(stats_graph_build_page·stats_graph_compute_page). 버퍼는 웹 것(PSRAM, 1회) */
    static stats_window_t *s_web_win = NULL;
    static stats_gslot_t *s_web_gs = NULL;
    static stats_chain_t *s_web_tmp = NULL;
    if (!s_web_win) s_web_win = stats_window_alloc();
    if (!s_web_gs) s_web_gs = heap_caps_calloc(STATS_GRAPH_SERIES_COUNT, sizeof(stats_gslot_t), MALLOC_CAP_SPIRAM);
    if (!s_web_tmp) s_web_tmp = heap_caps_calloc(STATS_AGAR_MAX_SLOTS, sizeof(stats_chain_t), MALLOC_CAP_SPIRAM);
    if (!s_web_win || !s_web_gs || !s_web_tmp) return false;

    /* refresh_stats_graph와 같은 창: 오른쪽 끝 = 지금 - offset x 스케일 */
    uint32_t scale_sec = STATS_SCALE_SECONDS[scale];
    uint32_t now = rtc_sync_get_unix_time();
    uint64_t offset_sec = (uint64_t)offset * scale_sec;
    uint32_t window_end = (now > offset_sec) ? (uint32_t)(now - offset_sec) : 0;
    uint32_t window_start = (window_end > scale_sec) ? window_end - scale_sec : 0;
    if (!stats_window_load(s_web_win, scale, window_start, window_end)) return false;

    /* 웹의 보기: 보드는 번호로 받음 — 목록을 먼저 만들고(scan) 그 번호의 보드를 고름 */
    stats_view_t v = { .cat = view->cat, .mode = view->mode, .kind = view->kind };
    stats_graph_scan(&v);
    if (view->dev < v.dev_count) { memcpy(v.dev_mac, v.dev_list[view->dev], 6); v.dev_chosen = true; }
    int n = stats_graph_build_page(s_web_win, &v, s_web_gs, s_web_tmp);

    out->window_end = window_end;
    out->view.cat = v.cat;
    out->view.mode = v.mode;
    out->view.kind = v.kind;
    out->view.dev = 0;
    for (int d = 0; d < v.dev_count; d++) if (v.dev_chosen && memcmp(v.dev_list[d], v.dev_mac, 6) == 0) out->view.dev = (uint8_t)d;
    for (int c = 0; c < STATS_CAT_COUNT; c++) out->cat_has[c] = v.cat_has[c];
    out->dev_count = v.dev_count;
    memcpy(out->dev_mac, v.dev_list, sizeof(out->dev_mac));
    out->slot_count = n;
    ui_stats_series_t *dp[STATS_GRAPH_SERIES_COUNT];
    for (int s = 0; s < n; s++) {
        const stats_gslot_t *g = &s_web_gs[s];
        ui_stats_slot_t *sl = &out->slot[s];
        sl->chan_type = g->chan;
        stats_chain_attrs(&g->chain, &sl->attr, &sl->ord);   /* 옛 이름용(kn이 비었을 때) */
        if (g->avg) { sl->attr = 0; sl->ord = 0; }
        sl->rgb = g->rgb;
        sl->avg = g->avg;
        sl->use_alias = g->use_alias;
        snprintf(sl->kn, sizeof(sl->kn), "%s", g->kn);
        if (g->use_alias) {
            const char *al = device_config_get_alias(g->mac);   /* 웹은 원래 글자(한글) */
            if (al[0]) snprintf(sl->name, sizeof(sl->name), "%s", al);
            else snprintf(sl->name, sizeof(sl->name), "%02X%02X%02X", g->mac[3], g->mac[4], g->mac[5]);
        } else {
            sl->name[0] = '\0';
        }
        dp[s] = &sl->d;
    }
    stats_graph_compute_page(s_web_win, s_web_gs, n, dp);
    return true;
}

/* refresh_stats_overview_panel과 같은 줄들 — 웹은 정밀/간이 토글과 Agar 순환을 받은 값에서 고르므로 전부 보냄 */
bool ui_main_stats_overview(uint8_t scale, ui_stats_overview_t *out)
{
    if (!out || scale >= STATS_SCALE_COUNT) return false;
    static stats_window_t *s_web_ov_win = NULL;
    static stats_chain_t *s_web_ov_chains = NULL;
    if (!s_web_ov_win) s_web_ov_win = stats_window_alloc();
    if (!s_web_ov_chains) s_web_ov_chains = heap_caps_calloc(STATS_AGAR_MAX_SLOTS, sizeof(stats_chain_t), MALLOC_CAP_SPIRAM);
    if (!s_web_ov_win || !s_web_ov_chains) return false;

    uint32_t scale_sec = STATS_SCALE_SECONDS[scale];
    uint32_t now = rtc_sync_get_unix_time();
    uint32_t window_start = (now > scale_sec) ? now - scale_sec : 0;
    if (!stats_window_load(s_web_ov_win, scale, window_start, now)) return false;
    return stats_overview_compute(s_web_ov_win, s_web_ov_chains, out);   /* 2026-11-14 — 콘 개요와 같은 계산 */
}

/* 2026-10-23 — 기록 한 줄의 센싱 구분값(웹이 언어에 맞춰 이름을 만듦) */
void ui_main_stats_sensing_info(uint16_t sensing, uint8_t *ord)
{
    sreg_sensing_t g;
    *ord = sreg_get_sensing(sensing, &g) ? g.ordinal : 0;
}

void ui_main_stats_device_name(const uint8_t mac[6], char *out, size_t cap)
{
    const char *alias = device_config_get_alias(mac);  /* refresh_stats_table과 같음: Alias 우선 */
    if (alias[0] != '\0') snprintf(out, cap, "%s", alias);
    else find_node_name_by_mac(mac, out, cap);
}
