#include "ui_strings.h"
#include "fs.h"
#include "esp_log.h"
#include <stdio.h>

static const char *TAG = "UI";
#define SETTINGS_PATH  FS_MOUNT_POINT "/settings.bin"

/* 2026-09-07(임시 실험 — 비트맵 폰트엔 한글 글리프가 없음) — 기본값을 EN으로 강제.
 * 원복: UI_LANG_KO로 되돌리면 됨 */
static ui_lang_t s_lang = UI_LANG_EN;

static const char *s_table[STR_COUNT][UI_LANG_COUNT] = {
    [STR_LOGO_TITLE]     = { "플렉스팜", "FlexFarm" },
    [STR_TAB_DASHBOARD]  = { "상황판", "Dashboard" },
    [STR_TAB_STATISTICS] = { "통계",   "Sensor-Statistics" },
    [STR_TAB_OPTION]     = { "설정",   "Settings" },
    [STR_TAB_LOG]        = { "로그",   "Log" },
    [STR_GROUP_CNTL]     = { "제어기", "CNTL" },
    [STR_GROUP_SENSOR]   = { "측정기", "Sensor" },
    [STR_GROUP_CAMERA]   = { "영상",   "Camera" },
    [STR_GROUP_SYSTEM]   = { "시스템", "System" },
    [STR_LABEL_LANGUAGE] = { "언어",   "Language" },
    [STR_STATUS_CONNECTING]  = { "연결 대기 중",             "Waiting for connection" },
    [STR_STATUS_CONNECTED]   = { "연결됨",                 "Connected" },
    [STR_MSG_PAIR_CONFIRM]   = { "연결을 허용할까요?",     "Allow this connection?" },
    [STR_MSG_UNPAIR_CONFIRM] = { "이 연결을 해제할까요?",   "Disconnect this connection?" },
    [STR_BTN_CONFIRM]        = { "확인",                   "OK" },
    [STR_BTN_CANCEL]         = { "취소",                   "Cancel" },
    [STR_STATUS_CANCEL_PENDING] = { "종료 대기 중...",         "Finishing..." },
    [STR_BTN_YES]            = { "예",                     "Yes" },
    [STR_BTN_NO]             = { "아니오",                 "No" },
    [STR_PANEL_SUMMARY]           = { "시스템",                 "System" },   /* 12-01 개발자: 콘은 System */
    [STR_PANEL_NO_SENSOR]         = { "연결된 측정기 없음",     "No sensor device" },
    [STR_PANEL_NO_CAMERA]         = { "연결된 카메라 없음",     "No camera device" },
    [STR_PANEL_NO_PAIRED_DEVICE]  = { "연결된 장치 없음",       "No connected device" },
    [STR_PANEL_SENSOR_TODO]       = { "(값/명령 UI는 다음에 추가 예정)", "(Values/commands coming soon)" },
    [STR_PANEL_NO_PHOTO_YET]      = { "(사진 없음)",             "(No photo yet)" },
    [STR_STATUS_OK]               = { "정상",                   "OK" },
    [STR_STATUS_PAIRED]           = { "페어됨",                 "Paired" },
    [STR_STATUS_ACTIVE]           = { "통신 중",                 "Active" },
    [STR_BTN_CAPTURE_NOW]         = { "지금촬영",                 "Shot now" },  /* 10-05 사용자 — 짧게 */
    [STR_BTN_RENEW_LIST]          = { "목록갱신",                 "Refresh" },
    [STR_PANEL_LIST]              = { "목록",                     "List" },
    [STR_PANEL_PICTURE]           = { "미리보기 - 원본은 웹에서", "Thumbnail - Full size on WEB" },
    [STR_MSG_DELETE_PHOTO_CONFIRM]   = { "이 사진을 삭제할까요?",       "Delete this photo?" },
    [STR_CAPTURE_STAGE1_PROGRESS]    = { "1. 카메라에 명령 전달 중...", "1. Sending command to camera..." },
    [STR_CAPTURE_STAGE1_DONE]        = { "1. 카메라에 명령 전달 완료", "1. Command delivered" },
    [STR_CAPTURE_STAGE2_INIT_NEEDED] = { "2. 카메라 초기화 중...",     "2. Initializing camera..." },
    [STR_CAPTURE_STAGE2_INIT_DONE]   = { "2. 카메라 초기화 완료",     "2. Camera initialized" },
    [STR_CAPTURE_STAGE2_CAPTURING]   = { "2. 촬영 중...",             "2. Capturing..." },
    [STR_CAPTURE_STAGE2_SUCCESS]     = { "2. 촬영 완료",               "2. Capture complete" },
    [STR_CAPTURE_STAGE2_FAILED]      = { "2. 촬영 실패",               "2. Capture failed" },
    [STR_CAPTURE_STAGE2_NORESPONSE]  = { "2. 카메라 응답 없음",        "2. No response from camera" },
    [STR_CAPTURE_STAGE3_PROGRESS]    = { "3. 목록 갱신 중...",         "3. Refreshing list..." },
    [STR_CAPTURE_STAGE3_DONE]        = { "3. 목록 갱신 완료",         "3. List refreshed" },
    [STR_CAPTURE_STAGE3_UNKNOWN]     = { "3. 상태 확인 불가 — 목록갱신으로 다시 확인하세요",
                                          "3. Unable to verify — use Renew list to check again" },
    [STR_FETCH_CONNECTING]           = { "사진 가져오는 중...",         "Fetching photo..." },
    [STR_FETCH_PROGRESS_FMT]         = { "사진 가져오는 중... %d%%",   "Fetching photo... %d%%" },
    [STR_FETCH_PROGRESS_ETA_FMT]     = { "사진 가져오는 중... %d%% (약 %d초 남음)",
                                          "Fetching photo... %d%% (~%ds left)" },
    [STR_FETCH_DONE]                 = { "가져오기 완료",               "Photo received" },
    [STR_FETCH_FAILED]               = { "가져오기 실패",               "Failed to fetch photo" },
    [STR_FETCH_STALLED]              = { "응답 없음 — 연결 상태를 확인하세요", "No response — check connection" },
    [STR_BTN_DELETE_ALL]             = { "모두삭제",                    "Delete all" },
    [STR_MSG_DELETE_ALL_CONFIRM]     = { "모두 지울까요?",             "Delete all photos?" },
    [STR_DELETEALL_STAGE1_PROGRESS]  = { "1. 접수 확인 중...",          "1. Waiting for camera to receive..." },
    [STR_DELETEALL_STAGE1_DELETING_FMT] = { "1. 삭제 중... (%u개)",     "1. Deleting... (%u files)" },
    [STR_DELETEALL_STAGE1_DONE]      = { "1. 삭제 완료",               "1. Deleted" },
    [STR_DELETEALL_STAGE1_FAILED]    = { "1. 삭제 실패",               "1. Delete failed" },
    [STR_DELETEALL_STAGE1_NORESPONSE] = { "1. 카메라 응답 없음",        "1. No response from camera" },
    [STR_DELETEALL_STAGE1_STOPPED_FMT] = { "1. 삭제 중단됨 — 완료 응답 없음(%u개 접수 후)",
                                          "1. Delete stopped — no completion response (after receiving %u)" },
    [STR_DELETEALL_STAGE2_PROGRESS]  = { "2. 목록 갱신 중...",         "2. Refreshing list..." },
    [STR_DELETEALL_STAGE2_DONE]      = { "2. 목록 갱신 완료",         "2. List refreshed" },
    [STR_DELETEALL_STAGE2_UNKNOWN]   = { "2. 상태 확인 불가 — 목록갱신으로 다시 확인하세요",
                                          "2. Unable to verify — use Renew list to check again" },
    [STR_LIST_STAGE1_PROGRESS]       = { "1. 가져오기 명령 전송 중...", "1. Sending fetch command..." },
    [STR_LIST_STAGE1_DONE]           = { "1. 가져오기 명령 전송됨",     "1. Fetch command sent" },
    [STR_LIST_STAGE1_NORESPONSE]     = { "1. 카메라 응답 없음",         "1. No response from camera" },
    [STR_LIST_STAGE2_PROGRESS]       = { "2. 목록 수신 중...",           "2. Receiving list..." },
    [STR_LIST_STAGE2_SUCCESS]        = { "2. 목록 수신 성공",           "2. List received" },
    [STR_LIST_STAGE2_MISMATCH_FMT]   = { "2. 목록 수신 실패: 개수 불일치(%u/%u개)",
                                          "2. List receive failed: count mismatch (%u/%u)" },
    [STR_LIST_STAGE2_STALLED_FMT]    = { "2. 목록 수신 실패: 응답 없음(%u/%u개)",
                                          "2. List receive failed: no response (%u/%u)" },
    [STR_LIST_EMPTY]                 = { "사진 없음",                   "No Picture" },
    [STR_LABEL_CAPTURE_INTERVAL]     = { "촬영 주기",                   "Capture interval" },
    [STR_LABEL_RESPONSE_INTERVAL]    = { "응답성",                     "Responsiveness" },
    /* 2026-10-21(사용자 설계 — AI 학습용 고정 촬영) — 자동 노출/색과 끈 때의 수동값 */
    [STR_LABEL_AUTO_IMAGE]           = { "자동 노출/색 (AGC/AEC/AWB)", "Auto exposure/color (AGC/AEC/AWB)" },
    [STR_LABEL_MAN_EXPOSURE]         = { "노출(줄)",                    "Exposure (lines)" },
    [STR_LABEL_MAN_GAIN]             = { "게인(배)",                    "Gain (x)" },
    [STR_LABEL_MAN_AWB]              = { "AWB(배)",                     "AWB (x)" },
    [STR_LABEL_MAN_AWB_R]            = { "R",                           "R" },
    [STR_LABEL_MAN_AWB_G]            = { "G",                           "G" },
    [STR_LABEL_MAN_AWB_B]            = { "B",                           "B" },
    [STR_LABEL_XCLK]                 = { "픽셀클럭(XCLK)",              "Pixel clock (XCLK)" },
    [STR_CAPTURE_QUEUED_TOAST]       = { "캠 접속 대기 중 - 다음 접속 때 촬영합니다", "Waiting for CAM - it will shoot on next wake" },
    [STR_BTN_NOT_CONNECTED]          = { "연결안됨", "Offline" },
    [STR_FMT_CAPTURE_ON_WAKE]        = { "캠이 깨어나면 촬영합니다(최대 약 %u초)", "Shoots when the CAM wakes (up to ~%us)" },
    [STR_OPT_XCLK_LIST]              = { "5MHz\n10MHz\n20MHz",  "5MHz\n10MHz\n20MHz" },   /* 2026-10-21 — 24MHz 뺌(ui_main s_xclk_values 주석) */
    [STR_LABEL_SENS_MEASURE_INTERVAL]    = { "측정 주기",                 "Measure period" },
    [STR_OPT_SENS_MEASURE_INTERVAL_LIST] = { "15초\n1분\n10분", "15S\n1M\n10M" },   /* 2026-10-27, 11-12 최대 10분 */
    [STR_BTN_APPLY]                  = { "적용",                       "Apply" },
    [STR_CONFIG_APPLY_PROGRESS]      = { "설정 적용 중...",             "Applying settings..." },
    [STR_CONFIG_APPLY_STALLED]       = { "응답 없음 — 연결 상태를 확인하세요", "No response — check connection" },
    [STR_TITLE_ERROR_LIST]           = { "에러/워닝 상태",               "Error / Warning status" },
    [STR_ERROR_LIST_EMPTY]           = { "(없음)",                     "(None)" },
    [STR_TITLE_WEB_QR]               = { "웹 접속 QR",                 "Web Access QR" },
    [STR_MSG_WEB_QR_NO_IP]           = { "아직 IP가 없습니다",          "No IP yet" },
    [STR_LABEL_RESTART_DEVICE]       = { "장치 재시작",                 "Restart device" },
    [STR_BTN_RESTART]                = { "재시작",                     "Restart" },
    [STR_MSG_RESTART_CONFIRM]        = { "정말 재시작하시겠습니까?",     "Do you want restart?" },
    /* 영문일 때는 단위를 S/M/H로 축약(2026-08-08, 사용자 지시) — 값(초 단위)은
     * s_capture_interval_values/s_response_interval_values와 순서가 반드시 같아야 함 */
    [STR_OPT_CAPTURE_INTERVAL_LIST]  = { "끄기\n30초\n1시간\n3시간\n8시간\n12시간", "Off\n30S\n1H\n3H\n8H\n12H" },  /* 2026-10-19(사용자 지시) — 30초는 시험용, 나머지는 운영 주기 */
    /* 2026-08-10 CAM Deep Sleep 전환 — 값 구간 재정의(1/3/10/30/1800초), 짧은 라벨만
     * 표시하고 뜻은 별도 도움말 텍스트로(STR_RESPONSE_HELP_0..4, 아래) — 순서는
     * ui_main.c의 s_response_interval_values와 반드시 같이 맞출 것 */
    /* 2026-08-11, 사용자 지시 — 첫 단계는 더 이상 리터럴 초 값이 아니라(값 자체가 0으로
     * 바뀜, ui_main.c의 s_response_interval_values 참고) "즉시"/"Live" 라벨로 고정 */
    /* 2026-09-05(사용자 지시) — 마지막 단계를 30분->1분으로 조정(센스 MIN(응답성,측정주기)
     * 계산의 상한이 너무 크면 실효성이 없어서, ui_main.c의 s_response_interval_values와
     * 반드시 같이 맞출 것) */
    [STR_OPT_RESPONSE_INTERVAL_LIST] = { "즉시\n3초\n10초\n30초\n1분",      "Live\n3S\n10S\n30S\n1M" },
    [STR_LABEL_TIME]                 = { "시각",                       "Time" },
    [STR_BTN_SET_TIME]               = { "설정",                       "Set" },
    [STR_TITLE_SET_TIME]             = { "시각 설정",                   "Set time" },
    [STR_PANEL_DEV_LOG]              = { "Dev Log",                    "Dev Log" },  /* 2026-09-27 — 전력 로그 자리, 로그는 영문 고정 */
    [STR_RESPONSE_HELP_0] = { "성능모드 — 즉시 반응(사실상 상시 동작)",
                               "Performance mode - responds instantly (effectively always on)" },
    [STR_RESPONSE_HELP_1] = { "동작확인 모드 — Sleep이 실제로 도는지 테스트용",
                               "Verify mode - for checking that sleep cycling actually works" },
    [STR_RESPONSE_HELP_2] = { "균형모드 — 절전되면서도 사용성 적절",
                               "Balanced mode - power-saving with reasonable usability" },
    [STR_RESPONSE_HELP_3] = { "절전모드 — 참을 수 있으면 배터리 오래감",
                               "Power-save mode - longer battery life if you can wait" },
    [STR_RESPONSE_HELP_4] = { "최대절전모드 — 수동촬영은 포기, 자동촬영분만 확인",
                               "Max power-save - manual capture unavailable, auto-captures only" },
    [STR_LABEL_ADAPTIVE_RESPONSE]     = { "적응형 반응시간",           "Adaptive responsiveness" },
    [STR_OPT_ADAPTIVE_RESPONSE_LIST]  = { "10초\n30초\n1분\n5분",           "10S\n30S\n1M\n5M" },
    [STR_HELP_ADAPTIVE_RESPONSE]      = { "조작이 멈출 때까지 절전하지 않음",
                                           "Won't power-save until you stop interacting" },
    [STR_BTN_PAUSE]                   = { "일시멈춤",                  "Pause" },
    [STR_BTN_RESUME]                  = { "재개",                      "Resume" },
    [STR_PANEL_GENERAL_LOG]           = { "일반 로그",                 "General Log" },
    [STR_LABEL_WEB]                   = { "웹",                       "Web" },
    [STR_LABEL_MEMORY]                = { "메모리",                   "Memory" },
    [STR_LABEL_STORAGE]               = { "저장공간",                 "Storage" },
    [STR_LABEL_PICTURE]               = { "사진",                     "Picture" },
    [STR_LABEL_TOTAL]                 = { "전체",                     "Total" },
    /* 인자 순서(%s 카테고리, %u 개수)는 두 언어 버전이 반드시 동일해야 함 — printf 포맷은
     * 언어별로 인자 순서를 못 바꿈(위치지정자 미사용) */
    [STR_MSG_STORAGE_CLEANUP]         = { "저장공간 정리: %s 오래된 기록 %u개 삭제(공간 확보)",
                                           "Storage cleanup: %s - deleted %u oldest records to free space" },
    [STR_LABEL_BATTERY]               = { "배터리",                   "Battery" },
    [STR_LABEL_NETWORK]               = { "네트워크",                 "Network" },
    [STR_NETWORK_MODE_AP]             = { "독립",                     "AP" },
    [STR_NETWORK_MODE_STA]            = { "종속",                     "STA" },
    [STR_BTN_FIND]                    = { "찾기",                     "Find" },
    [STR_MSG_NETWORK_MODE_RESTART_CONFIRM] = { "네트워크 모드를 바꾸려면 재시작해야 합니다. 지금 재시작할까요?",
                                                "Changing network mode requires a restart. Restart now?" },
    [STR_TITLE_WIFI_SCAN]             = { "WiFi 검색",                 "WiFi Scan" },
    [STR_MSG_WIFI_SCANNING]           = { "검색 중...",                "Scanning..." },
    [STR_MSG_WIFI_SCAN_EMPTY]         = { "검색된 네트워크가 없습니다", "No networks found" },
    [STR_LABEL_WIFI_PASSWORD]         = { "비밀번호",                 "Password" },
    [STR_BTN_CONNECT]                 = { "연결",                     "Connect" },
    [STR_MSG_WIFI_CONNECTING]         = { "연결 중...",                "Connecting..." },
    [STR_MSG_WIFI_CONNECT_FAILED]     = { "연결 실패",                 "Connection failed" },
    [STR_MSG_WIFI_STAGE_DISCONNECTING] = { "기존 연결 정리 중...",     "Clearing previous connection..." },
    [STR_MSG_WIFI_STAGE_AUTHENTICATING] = { "인증 시도 중...",         "Authenticating..." },
    [STR_STATUS_NOT_CONNECTED]        = { "아직 연결된 네트워크 없음", "Not connected yet" },
    [STR_STATUS_NO_AP]                = { "AP 없음",                  "No AP" },
    [STR_STATUS_NO_CONNECTION]        = { "연결 안 됨",               "No connection" },
    [STR_TAG_WIFI_CONNECTED]          = { "[연결됨] ",                "[Connected] " },
    [STR_BTN_RESCAN]                  = { "다시 찾기",                 "Rescan" },
    [STR_BTN_CLOSE]                   = { "닫기",                     "Close" },
    [STR_MSG_WIFI_CREDENTIALS_RESTART_CONFIRM] = { "네트워크 정보가 저장되었습니다. 적용하려면 재시작해야 합니다. 지금 재시작할까요?",
                                                     "Network settings saved. Restart to apply. Restart now?" },
    [STR_BTN_SHOW]                    = { "보기",                     "Show" },
    [STR_BTN_HIDE]                    = { "숨김",                     "Hide" },
    [STR_CONNECT_FAILED]              = { "연결 실패",                 "Connect failed" },
    [STR_DISCONNECT_SUCCESS]          = { "연결 해제됨",               "Disconnected" },
    [STR_LIST_FETCH_SUCCESS]          = { "목록 수신 완료",             "List received" },
    [STR_LIST_FETCH_FAILED]           = { "목록 가져오기 실패",         "Failed to fetch list" },
    /* 2026-09-05(사용자 설계) — sensor_channel_type_t(esp_now_link.h) enum 순서와 반드시
     * 같이 맞출 것: NONE=0(미사용), TEMP_C, HUMI_PCT, CO2_PPM */
    /* 2026-09-15(사용자 지시 — "테이블에 들어가는 것도 마찬가지로 짧게") — Overview/그래프뿐
     * 아니라 통계 표 ITEM 칸 등 chan_type_to_strs()를 쓰는 모든 곳에 공통 적용됨 */
    [STR_CHAN_LABEL_TEMP_C]           = { "T",                          "T" },
    [STR_CHAN_UNIT_TEMP_C]            = { "\xC2\xB0""C",                "\xC2\xB0""C" },
    [STR_CHAN_LABEL_HUMI_PCT]         = { "H",                          "H" },
    [STR_CHAN_UNIT_HUMI_PCT]          = { "%",                          "%" },
    [STR_CHAN_LABEL_CO2_PPM]          = { "이산화탄소",                  "CO2" },
    [STR_CHAN_UNIT_CO2_PPM]           = { "ppm",                        "ppm" },
    /* 2026-09-05 — %f 안 씀(newlib-nano+LVGL 둘 다 float printf 미지원 전례,
     * format_battery_display()와 동일 회피 — feedback_lvgl_no_percent_f 메모리 참고).
     * 값을 정수부/소수부(2자리)로 미리 쪼개서 넘김 */
    [STR_SENSOR_VALUE_ROW_FMT]        = { "%s %d.%02d%s (ID:%lu, Time: %02u:%02u:%02u)",
                                           "%s %d.%02d%s (ID:%lu, Time: %02u:%02u:%02u)" },
    [STR_SENSOR_VALUE_PENDING]        = { "측정 중...",                 "Measuring..." },
    [STR_SENSOR_VALUE_INVALID]        = { "부적합",                     "Invalid" },
    [STR_CHAN_LABEL_NH3_PPM]          = { "암모니아",                   "Ammonia" },
    [STR_CHAN_UNIT_NH3_PPM]           = { "ppm",                        "ppm" },
    /* 2026-09-06(사용자 설계) — 통계탭 값 판넬 */
    [STR_PANEL_STATS_PEAK]            = { "최대/최소",                  "Peak" },
    [STR_STATS_PEAK_ROW_FMT]          = { "%s: 최대 %d.%02d%s / 최소 %d.%02d%s",
                                           "%s: max %d.%02d%s / min %d.%02d%s" },
    [STR_STATS_PEAK_NO_DATA]          = { "데이터 없음",                "No data" },
    [STR_STATS_TABLE_HEADER_ITEM]     = { "센서",                       "Sensor" },
    [STR_STATS_TABLE_HEADER_VALUE]    = { "값",                         "Value" },
    [STR_STATS_TABLE_HEADER_TIME]     = { "시간",                       "Time" },
    [STR_STATS_TABLE_EMPTY]           = { "저장된 값 없음",              "No data yet" },
    [STR_STATS_PAGE_FMT]              = { "%lu / %lu",                  "%lu / %lu" },
    /* 2026-09-08(사용자 지시 — "Prev10 -> '<< 10', <Prev -> '<', Next> -> '>', Next10 ->
     * '10 >>'") — 기호는 언어 무관이라 ko/en 동일 */
    [STR_BTN_PREV_PAGE]               = { " < ",                    " < " },
    [STR_BTN_NEXT_PAGE]               = { " > ",                    " > " },
    /* 2026-09-07(통계탭 레이아웃 재설계, 사용자 설계) */
    /* 2026-09-07 재수정 — X/N/A를 매 줄마다 반복하면 이산화탄소처럼 긴 값이 줄바꿈되던 문제가
     * 있어서(사용자 실기 확인: "흰색 밑줄"), 범례를 제목 옆에 한 번만 두고 각 줄은 숫자만 */
    [STR_PANEL_STATS_OVERVIEW]        = { "개괄 (최대 / 최소 / 평균)",   "Overview (Max / Min / Avg)" },
    [STR_STATS_SCALE_OPTIONS]         = { "1시간\n12시간\n1일\n3일\n1주",
                                           "1h\n12h\n1d\n3d\n1w" },
    [STR_STATS_OVERVIEW_ROW_FMT]      = { "%s[%s]: %d.%02d / %d.%02d / %d.%02d",
                                           "%s[%s]: %d.%02d / %d.%02d / %d.%02d" },
    [STR_STATS_OVERVIEW_NO_DATA]      = { "데이터 없음",                "No data" },
    [STR_BTN_JUMP_PREV10]             = { "<< 10",                    "<< 10" },
    [STR_BTN_JUMP_NEXT10]             = { "10 >>",                    "10 >>" },
    [STR_BTN_DELETE_STATS]            = { "전체 삭제",                   "Delete All" },
    [STR_CONFIRM_DELETE_STATS]        = { "저장된 통계값을 전부 삭제할까요?\n되돌릴 수 없습니다.",
                                           "Delete all saved statistics?\nThis cannot be undone." },
    [STR_LABEL_GRAPH_PLACEHOLDER]     = { "그래프 (준비 중)",           "Graph (coming soon)" },
    [STR_BTN_DISCONNECT]              = { "연결끊기",                   "Disconnect" },
    [STR_LABEL_ALIAS]                 = { "별칭",                       "Alias" },
    [STR_LABEL_CONNECTED]             = { "연결됨",                     "Connected" },
    [STR_LABEL_PENDING]               = { "대기중",                     "Pending" },
    [STR_LABEL_AUTO_CONNECT_KNOWN]    = { "이전 연결 장치 자동연결",     "Auto-connect known devices" },
    [STR_LABEL_AUTO_CONNECT_NEW]      = { "신규 접속 장치 자동연결",     "Auto-connect incoming devices" },
    [STR_LABEL_MEASURE_SHORT]         = { "측정",                       "Measure" },
    [STR_ERR_DESC_RECV_BUF_ALLOC]        = { "수신 버퍼 할당 실패",             "Receive buffer alloc failed" },
    [STR_ERR_DESC_PANEL_BUF_ALLOC]       = { "판넬 버퍼 할당 실패",             "Panel buffer alloc failed" },
    [STR_ERR_DESC_STA_CRED_ALLOC]        = { "STA 자격증명 할당 실패",          "STA credential alloc failed" },
    [STR_ERR_DESC_NOT_PAIRED]            = { "페어링 끊김 — 재연결 시도",       "Not paired - reconnecting" },
    [STR_ERR_DESC_TX_QUEUE_FULL]         = { "전송 큐 가득 — 요청 버려짐",       "TX queue full - request dropped" },
    [STR_ERR_DESC_CHUNK_MISSING]         = { "청크 누락",                     "Chunk missing" },
    [STR_ERR_DESC_CRC_MISMATCH]          = { "CRC 불일치",                    "CRC mismatch" },
    [STR_ERR_DESC_DECODE_FAIL]           = { "JPEG 디코드 실패",               "JPEG decode failed" },
    [STR_ERR_DESC_CAPTURE_FAILED]        = { "촬영 실패",                     "Capture failed" },
    [STR_ERR_DESC_CAPTURE_NORESPONSE]    = { "지금촬영 무응답",               "Capture no response" },
    [STR_ERR_DESC_AUTO_CAPTURE_GAVEUP]   = { "주기 촬영 3번 실패",            "Auto capture failed 3 times" },
    [STR_ERR_DESC_FONT_FILE_MISSING]     = { "폰트 파일 없음",                 "Font file missing" },
    [STR_ERR_DESC_FONT_BUF_ALLOC]        = { "폰트 버퍼 할당 실패",             "Font buffer alloc failed" },
    [STR_ERR_DESC_FONT_FILE_OPEN]        = { "폰트 파일 열기 실패",             "Font file open failed" },
    [STR_ERR_DESC_FONT_CREATE]           = { "폰트 생성 실패",                 "Font creation failed" },
    [STR_ERR_DESC_HTTPD_START]           = { "웹서버 시작 실패",               "Web server start failed" },
    [STR_ERR_DESC_RTC_SET_FAILED]        = { "RTC 시각설정 실패",             "RTC time set failed" },
    [STR_ERR_DESC_CONFIG_FILE_MISMATCH]  = { "설정 파일 형식 불일치(기본값)",   "Config file mismatch (defaults)" },
    [STR_ERR_DESC_SD_MOUNT_FAILED]       = { "SD카드 마운트 실패",             "SD card mount failed" },
    [STR_ERR_DESC_UNKNOWN]               = { "알 수 없는 에러",               "Unknown error" },
    [STR_WARN_DESC_SD_BAD_ENTRY]         = { "SD 손상 의심 항목 제외됨",       "SD damaged entries skipped" },
    [STR_WARN_DESC_BACKUP_DUE]           = { "통계 백업할 때가 됨(웹 통계 → 백업)", "Statistics backup due (web app: Statistics > Backup)" },
    [STR_WARN_DESC_SD_NOT_DUAL]          = { "SD 한 벌 저장 중(포맷하면 이중 저장)", "SD stores a single copy (format to make it dual)" },
    [STR_WARN_DESC_SD_VOL_REPAIRED]      = { "SD 한쪽 손상을 다른 쪽으로 복구함(카드 상태 주의)", "SD volume damage repaired from the other copy (watch the card)" },
    [STR_WARN_DESC_SD_VOL_FAILED]        = { "SD 한쪽 사용 중지 - 카드 교체 준비", "SD volume out of use - prepare a card replacement" },
    [STR_WARN_DESC_UNKNOWN]              = { "알 수 없는 워닝",               "Unknown warning" },

    [STR_STATUS_SD_IO_ERROR_MSG] = { "오류 - 상태버튼을 눌러 조치하세요",        "error - tap the status button to act" },
    [STR_STATUS_SD_UNMOUNTED]    = { "미마운트",                                  "not mounted" },
    [STR_STATUS_SD_EJECTED]      = { "꺼냄(다시 쓰려면 꺼내기 아이콘)",            "ejected (tap the eject icon to use again)" },
    [STR_MSG_SD_EJECT_CONFIRM]   = { "SD를 멈출까요? 진행 중인 저장을 마치고 멈춥니다. 멈춘 동안 측정값은 내부 플래시에 쌓이고 사진은 저장하지 않습니다.",
                                     "Stop the SD card? Saving in progress finishes first. While stopped, measurements are kept in internal flash and photos are not saved." },
    [STR_MSG_SD_EJECT_DONE]      = { "SD를 멈췄습니다. 이제 전원을 끄거나 카드를 빼도 됩니다.",
                                     "SD card stopped. You can now power off or remove the card." },
    [STR_MSG_SD_EJECTING]        = { "저장을 마치고 SD를 멈추는 중입니다...", "Finishing saves and stopping the SD card..." },
    [STR_MSG_SD_REMOUNTING]      = { "SD를 다시 연결하는 중입니다...",         "Reconnecting the SD card..." },
    [STR_MSG_SD_EJECT_FAIL]      = { "SD 멈추기 중 오류가 있었습니다. 카드를 빼기 전에 잠시 기다려 주세요.",
                                     "An error occurred while stopping the SD card. Wait a moment before removing it." },
    [STR_BTN_SD_RECONNECT]       = { "재마운트",                       "Remount" },
    [STR_BTN_SD_FORMAT]          = { "포맷",                          "Format" },
    [STR_MSG_SD_FORMAT_CONFIRM]  = { "SD카드를 포맷하면 저장된 모든 사진/측정기록이 삭제됩니다. 계속하시겠습니까?",
                                      "Formatting the SD card will erase all stored photos and measurement records. Continue?" },
    [STR_MSG_SD_RECONNECT_OK]    = { "SD 재연결 성공",                 "SD reconnected successfully" },
    /* 2026-10-15(SD 개선 4단계) — 예전엔 "콘을 재시작하세요" — 재연결이 카드를 처음부터 다시 잡으므로 재시작은 필요 없고, 전원을
     * 끄면 아직 내부 플래시로 안 간 마지막 1분치를 잃음 */
    [STR_MSG_SD_RECONNECT_FAIL]  = { "SD 재연결 실패 - 카드를 확인하거나 다른 카드를 꽂고 다시 재마운트하세요(전원은 끄지 마세요, 측정값은 보관 중)",
                                      "SD reconnect failed - check the card, or insert another card and tap Remount again (don't power off - measurements are being kept)" },
    [STR_MSG_SD_FORMAT_OK]       = { "SD 포맷 완료",                   "SD format complete" },
    [STR_MSG_SD_FORMAT_FAIL]     = { "SD 포맷 실패",                   "SD format failed" },
    [STR_ERR_DESC_SD_IO_FAIL]    = { "SD 읽기/쓰기 오류",               "SD read/write failure" },
    [STR_ERR_DESC_TOUCH_INIT_FAIL]    = { "터치/I2C 초기화 실패",           "Touch/I2C init failed" },
    [STR_ERR_DESC_BRIDGE_NORESPONSE]  = { "브릿지 1 응답 없음",             "Bridge 1 not responding" },
    [STR_ERR_DESC_CAN_BUS_OFF]        = { "CAN 버스 오프",                  "CAN bus off" },
    [STR_ERR_DESC_CAN_TX_STUCK]       = { "CAN 송신 응답 없음",             "CAN send not acknowledged" },
    [STR_ERR_DESC_BRIDGE2_NORESPONSE] = { "브릿지 2 응답 없음",             "Bridge 2 not responding" },
    [STR_WEB_LOCK_MSG]                = { "웹에서 사용 중입니다",           "Web access in use" },
    [STR_WEB_LOCK_TAKEOVER]           = { "웹 연결 끊고 사용",              "Disconnect web and use" },
    [STR_RESTORE_LOCK_MSG]            = { "측정 기록을 SD로 복원하는 중입니다\n몇 분 걸리며, 끝나면 자동으로 풀립니다",
                                          "Restoring measurement records to SD\nThis takes a few minutes and unlocks automatically" },
    [STR_MSG_STATS_BLOCKED_SD_FAIL] = { "SD 불량으로 통계를 조회할 수 없습니다. 상태버튼을 눌러 조치하세요.",
                                        "Statistics can't be viewed because the SD card is faulty. Tap the status button to take action." },
    [STR_BTN_DISMISS]            = { "지우기",                         "Dismiss" },
    [STR_BTN_SD_RESOLVE]         = { "해결",                           "Resolve" },
    [STR_TITLE_SD_RESOLVE]       = { "SD 조치 선택",                    "Resolve SD Issue" },
    /* 2026-09-15(사용자 지적 — "Air Temperature가 길어서... 뒤에 숫자가 보일꺼야") — 값이
     * 잘려 안 보이던 문제라 축약 표기로 변경 */
    [STR_OVERVIEW_AIR_TEMP]      = { "공기T",                          "Air T" },
    [STR_OVERVIEW_AIR_HUMI]      = { "공기H",                          "Air H" },
    [STR_OVERVIEW_AGAR_TEMP]     = { "Agar T",                         "Agar T" },
    /* 2026-09-15(사용자 지시 — "Precise/Basic... Precise보다 짧은 단어가 있을까?" -> "Fine 좋아") */
    [STR_PRECISION_PRECISE]      = { "정밀",                           "Fine" },
    [STR_PRECISION_BASIC]        = { "간이",                           "Basic" },
    [STR_AGAR_BLENDED]           = { "혼합",                           "Blended" },
    [STR_VIEW_GROUP_AIR]         = { "온습도",                         "Air" },
    [STR_VIEW_GROUP_AGAR]        = { "Agar",                           "Agar" },
    [STR_VIEW_GROUP_GAS]         = { "가스",                           "Gas" },
    [STR_VIEW_GROUP_TEMP]        = { "온도",                           "Temp" },
    [STR_LABEL_MEASURE_TINY] = { "측정", "M" },
    [STR_LABEL_BATTERY_TINY] = { "Bat", "Bat" },
    [STR_LABEL_CAPTURE_TINY] = { "촬영", "P" },
    [STR_LABEL_IMG_AUTO_TINY]   = { "Automatic", "Automatic" },   /* 2026-10-21(사용자 지시) — AGC/AEC/AWB 자동 */
    [STR_LABEL_IMG_MANUAL_TINY] = { "Manual", "Manual" },
    [STR_BTN_RECORD] = { "기록 보기", "View Record" },
    [STR_TITLE_RECORD] = { "기록", "Record" },
    [STR_LABEL_PERIOD] = { "기간:", "Period:" },
    [STR_LABEL_STORAGE_LEGEND] = { "[사용 %(여유 MB)]", "[Used % (MB free)]" },
    [STR_MSG_SD_RESOLVE_GUIDE] = { "제어기 전원을 끄지 마세요. 측정값은 내부 플래시에 보관 중입니다(SD로 아직 안 옮긴 값 %u개, 최대 7일).\n"
                                   "카드를 바꾸려면: 카드를 빼고 다른 카드를 꽂은 뒤 재마운트 — 새 카드에는 보관 중인 측정값이 자동으로 옮겨집니다.\n"
                                   "재마운트가 안 될 때만 포맷하세요(카드의 사진·기록이 지워집니다).\n"
                                   "재마운트·포맷은 10초쯤 걸립니다. 그동안 단추가 눌리지 않습니다.",
                                   "Don't power off the CNTL. Measurements are being kept in internal flash (%u not yet on SD, up to 7 days).\n"
                                   "To replace the card: take it out, insert another card, then tap Remount - kept measurements are moved to the new card automatically.\n"
                                   "Format only if Remount fails (it erases the card's photos and records).\n"
                                   "Remount and Format take about 10 seconds. Buttons don't respond meanwhile." },
    [STR_LABEL_FLASH]          = { "플래시 [MB]", "Flash [MB]" },
    [STR_LABEL_BACKUP]         = { "통계 백업", "Stats backup" },
    [STR_LABEL_BACKUP_NEVER]   = { "아직 없음", "never" },
    [STR_BTN_STATS_BACKUP]     = { "지금 백업", "Back up now" },
    [STR_BTN_BACKUP]           = { "백업", "Backup" },
    [STR_BTN_EXPORT]           = { "내보내기", "Export" },
    [STR_BTN_IMPORT]           = { "가져오기", "Import" },
    [STR_BTN_DELETE]           = { "지우기", "Delete" },
    /* 2026-10-16(사용자 지시 — "콘"은 개발자 용어, 사용자에겐 제어기/CNTL) — 백업 화면 첫 줄 "통계 백업: 3/5개 [지금 백업] [가져오기]"
     * (최근 날짜는 뺌 — 목록에서 지울 수도 있어서, 사용자 지시) */
    [STR_FMT_BACKUP_STATUS]    = { "%u/%u개", "%u/%u" },
    [STR_LABEL_BACKUP_LIST_EMPTY] = { "저장된 백업 없음", "No backups saved" },
    [STR_MSG_BACKUP_LOCAL_NOTE] = { "이 목록은 이 웹앱 안에만 있습니다. 웹앱을 지우면 함께 지워지니, 가끔 내보내기로 다른 곳에도 저장하세요.",
                                    "These backups live only inside this web app and are deleted with it - export one now and then to keep a copy elsewhere." },
    [STR_MSG_BACKUP_SAVED]     = { "백업 저장됨 - %u개", "Backup saved - %u records" },
    [STR_MSG_BACKUP_BAD_FILE]  = { "통계 백업 파일이 아니거나 손상됨", "Not a stats backup file, or it is damaged" },
    [STR_MSG_BACKUP_DELETE_CONFIRM] = { "이 백업을 지울까요?", "Delete this backup?" },
    [STR_BTN_STATS_RESTORE]    = { "복원", "Restore" },
    [STR_MSG_RESTORE_CONFIRM]  = { "이 백업 파일의 측정값을 제어기에 합칩니다(같은 값은 한 번만). 그래프 집계는 다시 계산됩니다. 계속할까요?",
                                   "Merge the measurements in this backup file into the CNTL (same values only once). Graph aggregates are recalculated. Continue?" },
    [STR_MSG_RESTORE_RUNNING]  = { "복원 중...", "Restoring..." },
    [STR_MSG_RESTORE_DONE]     = { "복원 완료 - %u개 추가, %u개는 이미 있음", "Restore complete - %u added, %u already present" },
    [STR_MSG_RESTORE_FAIL]     = { "복원 실패: %s", "Restore failed: %s" },
    [STR_FMT_FLASH_USAGE]      = { "앱 %s/%s, 데이터 %s/%s(통계 %s, 기타 %s, 여유 %s)",
                                   "App %s/%s, Data %s/%s (Stats %s, Other %s, Free %s)" },

    /* 2026-09-16(SR/Power Control) */
    [STR_PANEL_POWER_CONTROL]  = { "전원제어", "Power Control" },
    [STR_RELAY_DEFAULT_NAME_FMT] = { "릴레이 %d", "Relay %d" },
    [STR_RELAY_REMOTE_NAME]         = { "원격릴레이", "Remote relay" },
    [STR_RELAY_REMOTE_PENDING]      = { "확인 중", "Confirming" },
    [STR_RELAY_REMOTE_DISCONNECTED] = { "연결 끊김", "Disconnected" },
    [STR_LABEL_REMOTE_FAILSAFE]     = { "끊기면 끄기", "Off after link loss" },
    [STR_OPT_REMOTE_FAILSAFE_LIST]  = { "1분\n10분\n30분\n1시간", "1 min\n10 min\n30 min\n1 hour" },   /* 1분은 시험용(사용자 10-18) */
    [STR_FMT_BRIDGE_ITEM]           = { "브릿지%u: CH %u, %s", "Bridge%u: CH %u, %s" },   /* 번호 앞 띄어쓰기 없음(사용자) */
    [STR_FMT_BRIDGE_ITEM_NOCH]      = { "브릿지%u: %s", "Bridge%u: %s" },
    [STR_BRIDGE_STATE_OK]           = { "정상", "OK" },
    [STR_BRIDGE_STATE_SETTING]      = { "채널 설정 중", "Setting channel" },
    [STR_BRIDGE_STATE_NORESP]       = { "응답 없음", "No response" },
    [STR_BRIDGE_STATE_ABSENT]       = { "연결 안 됨", "Not connected" },
    [STR_BRIDGE_STATE_CANERR]       = { "CAN 오류", "CAN error" },
    [STR_STATUS_RELAY_ON]      = { "켬", "On" },     /* 2026-10-03(사용자 결정) — 한국어 켬/끔 */
    [STR_STATUS_RELAY_OFF]     = { "끔", "Off" },
    [STR_RELAY_NOT_CONFIGURED] = { "미설정", "Unset" },   /* 2026-11-12(사용자 결정) */
    [STR_MSG_RELAY_VALUE_CLAMPED] = { "값이 센서 범위를 벗어나 자동 조정됐습니다", "Value adjusted to fit sensor range" },
    [STR_LABEL_MANUAL_MODE] = { "강제", "Override" },  /* 2026-10-09(사용자) — 수동 → 강제 */
    [STR_TITLE_WARNING] = { "경고", "Warning" },
    [STR_MSG_OVERRIDE_WARNING] = { "설정을 무시하고 강제로 켜거나 끕니다.",
                                    "Override ignores configuration." },
    [STR_MSG_OVERRIDE_ON_SUMMARY] = { "강제 켬", "On by manual override" },
    [STR_MSG_OVERRIDE_OFF_SUMMARY] = { "강제 끔", "Off by manual override" },
    [STR_LABEL_CHAN_TYPE]      = { "측정 항목:", "Channel:" },
    [STR_OPT_CHAN_TYPE_LIST]   = { "온도\n이산화탄소", "Temperature\nCO2" },
    [STR_LABEL_SOURCE_KIND]    = { "기준 소스:", "Source:" },
    [STR_OPT_SOURCE_KIND_LIST] = { "그룹\n특정 장치", "Group\nSpecific device" },
    [STR_LABEL_SOURCE_STAT]    = { "통계:", "Statistic:" },
    [STR_OPT_SOURCE_STAT_LIST] = { "평균\n최대\n최소", "Average\nMax\nMin" },
    [STR_LABEL_PRECISION]      = { "정밀도:", "Precision:" },
    [STR_OPT_PRECISION_LIST]   = { "정밀\n간이", "Fine\nBasic" },
    [STR_LABEL_SOURCE_DEVICE]  = { "장치:", "Device:" },
    [STR_LABEL_DIRECTION]      = { "방향:", "Direction:" },
    [STR_OPT_DIRECTION_LIST]   = { "오르면 On\n내리면 On", "On when rising\nOn when falling" },
    [STR_LABEL_ON_THRESHOLD]   = { "On 임계값:", "On threshold:" },
    [STR_LABEL_OFF_THRESHOLD]  = { "Off 임계값:", "Off threshold:" },
    [STR_LABEL_MIN_HOLD]       = { "최소 유지:", "Min hold:" },
    [STR_OPT_MIN_HOLD_LIST]    = { "30초\n1분\n3분\n5분", "30S\n1M\n3M\n5M" },
    [STR_OPT_TREND_SAMPLE_LIST] = { "3\n5\n10", "3\n5\n10" },
    [STR_LABEL_TREND_ENABLE]   = { "추세 반영:", "Trend:" },
    [STR_LABEL_TREND_LOOKAHEAD] = { "추세 예측(초):", "Trend lookahead (sec):" },
    [STR_MSG_NO_SOURCE_DEVICE] = { "붙은 장치 없음", "No device available" },

    /* 2026-09-16(SR 팝업 재설계) */
    [STR_LABEL_AI_MODE]        = { "AI:", "AI:" },
    /* 2026-09-17(사용자 최종 문구 — "Turn On if Temperature Up to") */
    [STR_OPT_RISE_FALL_LIST]   = { "이상\n이하", "Up to\nBelow" },
    [STR_OPT_TURN_ACTION_LIST] = { "켬\n끔", "On\nOff" },
    /* 2026-09-16(사용자 지적 — "글 깨짐이 있고") — 비트맵 폰트(Montserrat, 영문 ASCII만)에
     * 없는 특수기호(→/±/°)를 썼다가 미싱글리프로 깨져 보였던 문제, 순수 ASCII로 교체 */
    [STR_SENTENCE_ARROW]       = { "->", "->" },
    [STR_LABEL_CENTER]         = { "기준값", "Center" },
    [STR_LABEL_MARGIN]         = { "오차(+/-)", "Margin (+/-)" },
    [STR_UNIT_TEMP]            = { "°C", "°C" },  /* 2026-09-17: 한/영 통일 — 비트맵 폰트에 ° 글리프 확인됨(U+00B0) */
    [STR_UNIT_CO2]             = { "ppm", "ppm" },
    [STR_LABEL_BASED_ON]       = { "기준:", "Based on:" },
    [STR_OPT_BASEDON_LIST]     = { "그룹\n장치", "Group\nDevice" },
    [STR_OPT_GROUP_CHOICE_TEMP_LIST] = { "공기 온도(기본)\n공기 온도(정밀)\nAgar 온도", "Air T (Basic)\nAir T (Fine)\nAgar" },
    [STR_LABEL_TREND_WINDOW]   = { "판단횟수:", "Trend samples:" },

    /* 2026-09-17(사용자 재작성 — "Turn On if Temperature Up to [값] +/- [오차] [단위]") */
    [STR_LABEL_RELAY_ACTION]    = { "동작:", "Action:" },
    [STR_LABEL_RELAY_ITEM]      = { "항목:", "Item:" },
    [STR_LABEL_RELAY_CONDITION] = { "조건:", "Condition:" },
    [STR_FMT_RELAY_SUMMARY]     = { "{item} {value} {dir}이면 {act}", "Turn {act} if {item} {dir} {value}" },
    [STR_LABEL_RELAY_MODE]           = { "방식", "Mode" },
    [STR_OPT_RELAY_MODE_LIST]        = { "미설정\n타이머\n센서 AI\n센서 수동", "Unset\nTimer\nSensor AI\nSensor Manual" },   /* 11-12 — 강제는 따로 */
    [STR_OPT_OVERRIDE_LIST]          = { "해제\n켬\n끔", "None\nOn\nOff" },
    [STR_RELAY_CHOOSE_CHAN]          = { "선택", "Select" },
    [STR_LABEL_TIMER_ON]             = { "켜기", "On for" },
    [STR_LABEL_TIMER_OFF]            = { "끄기", "Off for" },
    [STR_LABEL_DAY_NIGHT]            = { "낮·밤 구분", "Day/Night" },
    [STR_LABEL_DAY_START]            = { "낮 시작", "Day from" },
    [STR_LABEL_NIGHT_START]          = { "밤 시작", "Night from" },
    [STR_LABEL_DAY_ON]               = { "낮 켜기", "Day on" },
    [STR_LABEL_DAY_OFF]              = { "낮 끄기", "Day off" },
    [STR_LABEL_NIGHT_ON]             = { "밤 켜기", "Night on" },
    [STR_LABEL_NIGHT_OFF]            = { "밤 끄기", "Night off" },
    [STR_DUR_UNITS]                  = { "시간\n분\n초", "h\nm\ns" },
    [STR_FMT_RELAY_TIMER_SUMMARY]    = { "{on} 켜고 {off} 끄기 반복", "On {on}, off {off}, repeat" },
    [STR_FMT_RELAY_TIMER_DN_SUMMARY] = { "낮 {on}/{off}, 밤 {non}/{noff}", "Day {on}/{off}, Night {non}/{noff}" }  /* 콘 글꼴(Montserrat)에 가운뎃점이 없어 쉼표 */,
    [STR_LABEL_MANUAL_RELEASE]       = { "자동 해제", "Auto release" },
    [STR_OPT_MANUAL_RELEASE_LIST]    = { "끝없음\n10분\n30분\n1시간\n3시간", "Never\n10m\n30m\n1h\n3h" },
    [STR_SENTENCE_PLUSMINUS]   = { "+/-", "+/-" },
    [STR_UNIT_HUMI]            = { "%", "%" },
    [STR_CHANNEL_NAME_TEMP]    = { "온도", "Temperature" },
    [STR_CHANNEL_NAME_CO2]     = { "이산화탄소", "CO2" },
    [STR_DIRECTION_NAME_UPTO]  = { "이상", "Up to" },
    [STR_DIRECTION_NAME_BELOW] = { "이하", "Below" },

    [STR_TITLE_CONFIRM]  = { "확인", "Confirm" },
    [STR_TITLE_SETTING]  = { "설정", "Setting" },
    [STR_TITLE_NOTICE]   = { "알림", "Notice" },
    [STR_TITLE_PROGRESS] = { "진행 중", "In Progress" },

    [STR_BTN_VIEW] = { "보기", "View" },
    [STR_STATUS_QUOTA_FULL]       = { "상한 초과",     "Limit reached" },
    [STR_STATUS_CHOOSE]           = { "선택 필요",     "Choose slot" },
    [STR_TITLE_SLOT]              = { "자리 정하기",   "Choose slot" },
    [STR_MSG_SLOT_REPLACE_FMT]    = { "%s\n기존 %s을(를) 대치할까요?", "%s\nReplace %s?" },
    [STR_MSG_SLOT_ASK_FMT]        = { "%s\n대치할 자리를 고르거나 신규로 붙이세요.", "%s\nPick a slot to replace, or add as new." },
    [STR_MSG_SLOT_ASK_ONLY_FMT]   = { "%s\n빈 자리가 없습니다. 대치할 자리를 고르세요.", "%s\nNo free slot. Pick a slot to replace." },
    [STR_MSG_UNIT_ASK_FMT]        = { "%s\n대치할 배지보드를 고르거나 신규로 붙이세요.", "%s\nPick a substrate board to replace, or add as new." },
    [STR_MSG_UNIT_ASK_ONLY_FMT]   = { "%s\n빈 자리가 없습니다. 대치할 배지보드를 고르세요.", "%s\nNo free place. Pick a substrate board to replace." },
    [STR_GRAPH_CAT_TH]            = { "온습도", "T/H" },
    [STR_GRAPH_KIND]              = { "종류별", "Kind" },
    [STR_GRAPH_DEVICE]            = { "기기별", "Device" },
    [STR_GRAPH_AIRT]              = { "T", "T" },
    [STR_GRAPH_AIRH]              = { "H", "H" },
    [STR_GRAPH_AGART]             = { "Agar", "Agar" },
    [STR_GRAPH_AGAR]              = { "Agar", "Agar" },
    [STR_GRAPH_AGAR_FMT]          = { "Agar%d", "Agar%d" },
    [STR_GRAPH_AVG_FMT]           = { "평균 %s", "Avg %s" },
    [STR_HINT_ALIAS_LEN]          = { "8자 이내", "Up to 8 characters" },
    [STR_HINT_ALIAS_LEN_WEB]      = { "한글 3자, 영문 8자 이내", "Up to 3 Korean or 8 English characters" },
    [STR_LABEL_ALIAS_PREVIEW]     = { "콘 화면 표시", "On controller screen" },
    [STR_MSG_ALIAS_TOO_LONG]      = { "별명이 깁니다. 한글 3자, 영문 8자 이내로 해 주세요.", "Alias is too long. Use up to 3 Korean or 8 English characters." },
    [STR_MSG_SLOT_REPLACE_LIVE_FMT] = { "연결된 %s을(를) 끊고 대치할까요?", "Disconnect %s and replace it?" },
    [STR_BTN_REPLACE]             = { "대치",          "Replace" },
    [STR_BTN_NEW]                 = { "신규",          "New" },
    [STR_SLOT_LIVE]               = { "연결됨",        "connected" },
    [STR_SLOT_NOT_LIVE]           = { "연결 없음",     "not connected" },
    [STR_CAM_SLOT_FMT]            = { "캠 %u",         "Cam %u" },
    [STR_BTN_FORGET]              = { "완전히 지우기", "Forget" },
    [STR_MSG_FORGET_CONFIRM_FMT]  = { "%s\n자리와 기록을 모두 지울까요?\n(되돌릴 수 없음)", "%s\nDelete its slots and all records?\n(cannot be undone)" },
    [STR_LABEL_SLOTS]             = { "센서·캠 자리",  "Sensor/cam slots" },
    [STR_TITLE_SLOTS]             = { "자리 목록",     "Slots" },
    [STR_SLOTS_EMPTY]             = { "등록된 자리가 없습니다.", "No slots registered." },
    [STR_PENDING_AS_WAS]          = { "이전:",         "As was" },
    [STR_PENDING_NEW]             = { "새 장치",       "Newly incoming" },
    [STR_CAMERA_POPUP_LOADING]    = { "카메라 목록을 불러오는 중...", "Loading cameras..." },
    [STR_CAMERA_POPUP_NONE]       = { "카메라도 사진도 아직 없습니다.", "No cameras or photos yet." },
    [STR_AGAR_SLOT_FMT]           = { "Agar %d",       "Agar %d" },
    [STR_LABEL_SCREEN_OFF]        = { "화면 자동 꺼짐", "Screen off" },
    [STR_OPT_SCREEN_OFF_LIST]     = { "끄기\n1분\n5분\n10분", "Off\n1 min\n5 min\n10 min" },
    [STR_BTN_CALIB_RESET]         = { "보정 초기화",   "Calib Reset" },
    [STR_MSG_CALIB_RESET_CONFIRM] = { "센서 보정을 공장 상태로 되돌릴까요?\n센스가 깨어나면 실행합니다.",
                                      "Reset sensor calibration to factory?\nRuns when the sensor wakes." },
    [STR_MSG_CALIB_RESET_QUEUED]  = { "센스가 깨어나면 실행합니다. 결과는 알림 목록에 남습니다.",
                                      "Runs when the sensor wakes. The result goes to the alarm list." },
    [STR_LABEL_LIGHT_TEST]        = { "조명 테스트",   "Light Test" },
    [STR_FMT_LIGHT_OFF_IN]        = { "%d초 뒤 꺼짐", "Off in %ds" },   /* 2026-11-23(사용자 지시) — 꺼져 있으면 상한(30), 켜져 있으면 남은 초 */
    [STR_TITLE_BRIDGE_NEW]        = { "새 브릿지",     "New bridge" },
    [STR_MSG_BRIDGE_ASK_FMT]      = { "초록 LED가 빠르게 깜빡이는 브릿지는 어느 것인가요?\nMAC %s",
                                      "Which bridge is the one with the fast-blinking green LED?\nMAC %s" },
    [STR_BTN_BRIDGE_1]            = { "브릿지1 (실내 안테나)", "Bridge1 (indoor antenna)" },
    [STR_BTN_BRIDGE_2]            = { "브릿지2 (실외 안테나)", "Bridge2 (outdoor antenna)" },
    [STR_TITLE_BRIDGE]            = { "브릿지",        "Bridge" },
    [STR_MSG_BRIDGE_INFO_FMT]     = { "브릿지%u (%s)\nMAC: %s\n상태: %s", "Bridge%u (%s)\nMAC: %s\nState: %s" },
    [STR_BRIDGE_ANT_IN]           = { "실내 안테나",   "indoor antenna" },
    [STR_BRIDGE_ANT_OUT]          = { "실외 안테나",   "outdoor antenna" },
    [STR_BTN_BRIDGE_REASSIGN]     = { "다시 정하기",   "Reassign" },
    [STR_RELAY_REMOTE_NAME_FMT]   = { "원격릴레이%d", "Remote relay %d" },
    [STR_POWER_LOCAL]             = { "로컬",          "Local" },
    [STR_POWER_REMOTE]            = { "원격",          "Remote" },
    [STR_MSG_BRIDGE_REASSIGN_CONFIRM] = { "이 브릿지의 번호를 비우고 다시 시작시킵니다. 다시 붙으면 어느 브릿지인지 묻습니다.",
                                      "Clear this bridge's number and restart it? When it comes back you will be asked which bridge it is." },
    [STR_LABEL_PIN]               = { "PIN",           "PIN" },
    [STR_PIN_STATE_SET]           = { "설정됨",        "Set" },
    [STR_BTN_PIN_CHANGE]          = { "변경",          "Change" },
    [STR_PIN_TITLE_UNLOCK]        = { "PIN 입력",      "Enter PIN" },
    [STR_PIN_TITLE_SETUP]         = { "PIN 등록",      "Set up PIN" },
    [STR_PIN_TITLE_CONFIRM]       = { "같은 PIN을 한 번 더 입력하세요", "Enter the same PIN again" },
    [STR_PIN_TITLE_CURRENT]       = { "지금 PIN",      "Current PIN" },
    [STR_PIN_TITLE_NEW]           = { "새 PIN",        "New PIN" },
    [STR_PIN_SETUP_WARN]          = { "콘 화면 잠금을 풀 때와 웹에 접속할 때 쓰는 숫자 4자리입니다. 잊으면 공급 때 받은 복구 키로만 다시 정할 수 있으니 반드시 기억하세요.",
                                      "A 4-digit number to unlock this screen and to log in from the web. If you forget it, only the recovery key you received can reset it, so be sure to remember it." },
    [STR_PIN_WRONG]               = { "PIN이 맞지 않습니다",  "Wrong PIN" },
    [STR_PIN_MISMATCH]            = { "두 PIN이 다릅니다. 처음부터 다시 입력하세요", "The PINs do not match. Start again" },
    [STR_PIN_WAIT]                = { "너무 많이 틀렸습니다. 1분 뒤 다시 하세요", "Too many attempts. Try again in 1 minute" },
    [STR_PIN_SAVE_FAIL]           = { "PIN을 저장하지 못했습니다", "Could not save the PIN" },
    [STR_MSG_PIN_SET]             = { "PIN을 등록했습니다. 반드시 기억하세요.", "PIN set. Be sure to remember it." },
    [STR_MSG_PIN_CHANGED]         = { "PIN을 바꿨습니다. 웹은 새 PIN으로 다시 로그인해야 합니다.",
                                      "PIN changed. The web must log in again with the new PIN." },
    [STR_LOCKED_HINT]             = { "잠김 - 누르면 PIN 입력", "Locked - tap to enter PIN" },
    [STR_LABEL_AUTO_LOCK]         = { "자동 잠금",     "Auto lock" },
    [STR_OPT_AUTO_LOCK_LIST]      = { "끄기\n1분\n5분\n10분\n30분", "Off\n1 min\n5 min\n10 min\n30 min" },
    /* 2026-11-23(사용자 결정) — PIN 복구 키(공급 때 받은 숫자 8자리) */
    [STR_PIN_FORGOT]              = { "PIN을 잊으셨나요?", "Forgot PIN?" },
    [STR_PIN_TITLE_RECOVER]       = { "복구 키 8자리",  "8-digit recovery key" },
    [STR_PIN_RECOVER_INFO]        = { "공급 때 받은 복구 키를 넣으세요. 키를 잃어버렸으면 FlexFarm에 문의하세요.",
                                      "Enter the recovery key you received with the controller. If you lost it, contact FlexFarm." },
    [STR_PIN_RECOVER_NONE]        = { "이 콘에는 복구 키가 없습니다. FlexFarm에 문의하세요.", "This controller has no recovery key. Contact FlexFarm." },
    [STR_PIN_RECOVER_WRONG]       = { "복구 키가 맞지 않습니다", "Wrong recovery key" },
    [STR_FMT_PIN_RECOVER_WAIT]    = { "너무 많이 틀렸습니다. %d분 뒤 다시 하세요", "Too many attempts. Try again in %d min" },
    [STR_PIN_RECOVER_DONE]        = { "PIN을 초기화했습니다. 새 PIN을 정하세요.", "PIN reset. Set a new PIN." },
    /* 2026-11-23(사용자 결정 — 원격 접속 QR: 서버에 붙어 있으면 원격 웹앱, 아니면 현장 주소. 왜 그 QR인지와 밖에서 되는지를 알림) */
    [STR_QR_HOW]                  = { "휴대폰 카메라로 QR을 찍으면 웹페이지가 열립니다. 이 화면에서는 열 수 없습니다.",
                                      "Scan the QR code with your phone camera to open the web page. It cannot be opened on this screen." },
    [STR_QR_REMOTE]               = { "인터넷 서버로 연결됩니다. 현장 밖에서도 접속할 수 있습니다.",
                                      "Connects through the internet server. You can use it away from the site too." },
    [STR_QR_LOCAL_STA]            = { "같은 Wi-Fi(공유기)로 바로 연결됩니다. 이 Wi-Fi 안에서만 접속할 수 있습니다.",
                                      "Connects directly through the same Wi-Fi (router). Works only on this Wi-Fi." },
    [STR_QR_LOCAL_AP]             = { "인터넷 없이 플렉스팜 Wi-Fi로 연결됩니다. 가까이에서만 접속할 수 있습니다.",
                                      "Connects through the controller's own Wi-Fi without internet. Works only near the controller." },
    [STR_WEB_LOCAL]               = { "로컬",                       "Local" },   /* 2026-12-01(사용자 결정) — 웹 주소 줄 "로컬 <IP> · 인터넷" */
    [STR_WEB_NET]                 = { "인터넷",                     "Internet" },
    [STR_WEB_NET_OFF]             = { "인터넷 연결 안 됨",          "Internet off" },
};

void ui_lang_load(void)
{
    /* 2026-09-07(임시 실험) — 저장된 값(과거 KO 선택)이 EN 강제를 덮어쓰지 않도록 건너뜀.
     * 원복: 아래 주석 해제 */
    return;
#if 0
    FILE *f = fopen(SETTINGS_PATH, "rb");
    if (!f) return;  /* 파일 없음 — 첫 부팅, 기본값(UI_LANG_KO) 유지 */
    uint8_t val = 0;
    if (fread(&val, 1, 1, f) == 1 && val < UI_LANG_COUNT) {
        s_lang = (ui_lang_t)val;
    }
    fclose(f);
#endif
}

void ui_lang_set(ui_lang_t lang)
{
    if (lang >= UI_LANG_COUNT) return;
    s_lang = lang;

    FILE *f = fopen(SETTINGS_PATH, "wb");
    if (!f) {
        ESP_LOGW(TAG, "Language setting save failed (fopen)");
        return;
    }
    uint8_t val = (uint8_t)lang;
    fwrite(&val, 1, 1, f);
    fclose(f);
}

ui_lang_t ui_lang_get(void)
{
    return s_lang;
}

const char *ui_str(ui_str_id_t id)
{
    if (id >= STR_COUNT) return "";
    return s_table[id][s_lang];
}
