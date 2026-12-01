#pragma once

/**
 * 문자열 테이블 — ID로 문자열을 찾고, 현재 언어(한글/영문) 설정에 맞는 값을 반환.
 */

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    UI_LANG_KO = 0,
    UI_LANG_EN,
    UI_LANG_COUNT,
} ui_lang_t;

typedef enum {
    STR_LOGO_TITLE = 0,
    STR_TAB_DASHBOARD,
    STR_TAB_STATISTICS,
    STR_TAB_OPTION,
    /* 2026-09-06(사용자 지시) — 4번째 탭. 기존 통계탭에 있던 로그(일반로그+전력로그)를
     * 여기로 옮기고, 통계탭은 실제 시계열 통계/그래프로 용도 변경 */
    STR_TAB_LOG,
    STR_GROUP_CNTL,
    STR_GROUP_SENSOR,
    STR_GROUP_CAMERA,
    STR_GROUP_SYSTEM,
    STR_LABEL_LANGUAGE,
    STR_STATUS_CONNECTING,
    STR_STATUS_CONNECTED,
    STR_MSG_PAIR_CONFIRM,
    STR_MSG_UNPAIR_CONFIRM,
    STR_BTN_CONFIRM,
    STR_BTN_CANCEL,
    STR_STATUS_CANCEL_PENDING,
    STR_BTN_YES,
    STR_BTN_NO,
    STR_PANEL_SUMMARY,
    STR_PANEL_NO_SENSOR,
    STR_PANEL_NO_CAMERA,
    STR_PANEL_NO_PAIRED_DEVICE,
    STR_PANEL_SENSOR_TODO,
    STR_PANEL_NO_PHOTO_YET,
    STR_STATUS_OK,
    /* connectionless 모델(2026-08-10) — 요약판넬 상태문구, PAIRED(페어됨)/ACTIVE(통신 중) */
    STR_STATUS_PAIRED,
    STR_STATUS_ACTIVE,
    STR_BTN_CAPTURE_NOW,
    STR_BTN_RENEW_LIST,
    STR_PANEL_LIST,
    STR_PANEL_PICTURE,
    STR_MSG_DELETE_PHOTO_CONFIRM,
    STR_CAPTURE_STAGE1_PROGRESS,
    STR_CAPTURE_STAGE1_DONE,
    STR_CAPTURE_STAGE2_INIT_NEEDED,  /* 2026-08-21 핸드셰이크 재설계 — 카메라 초기화 필요할
                                         때만 순서대로 표시(불필요하면 건너뜀) */
    STR_CAPTURE_STAGE2_INIT_DONE,
    STR_CAPTURE_STAGE2_CAPTURING,
    STR_CAPTURE_STAGE2_SUCCESS,
    STR_CAPTURE_STAGE2_FAILED,
    STR_CAPTURE_STAGE2_NORESPONSE,
    STR_CAPTURE_STAGE3_PROGRESS,
    STR_CAPTURE_STAGE3_DONE,
    STR_CAPTURE_STAGE3_UNKNOWN,
    STR_FETCH_CONNECTING,
    STR_FETCH_PROGRESS_FMT,
    STR_FETCH_PROGRESS_ETA_FMT,
    STR_FETCH_DONE,
    STR_FETCH_FAILED,
    STR_FETCH_STALLED,
    STR_BTN_DELETE_ALL,
    STR_MSG_DELETE_ALL_CONFIRM,
    STR_DELETEALL_STAGE1_PROGRESS,
    STR_DELETEALL_STAGE1_DELETING_FMT,  /* 2026-08-21 — 접수 확인(개수 통보) 후 실제 삭제
                                            대기 단계, 개수 표시 */
    STR_DELETEALL_STAGE1_DONE,
    STR_DELETEALL_STAGE1_FAILED,
    STR_DELETEALL_STAGE1_NORESPONSE,
    STR_DELETEALL_STAGE1_STOPPED_FMT,   /* 2026-08-21 — 접수는 됐지만 완료 응답 없음 */
    STR_DELETEALL_STAGE2_PROGRESS,
    STR_DELETEALL_STAGE2_DONE,
    STR_DELETEALL_STAGE2_UNKNOWN,
    /* 목록가져오기 진행팝업 2단계(2026-08-11 재설계 — 배치화 이후 전체가 수백ms 안에 끝나서
     * 단계 표시가 있어야 사람 눈에 실제로 뭐가 되고 있는지 보임, 사용자 지시) */
    STR_LIST_STAGE1_PROGRESS,
    STR_LIST_STAGE1_DONE,
    STR_LIST_STAGE1_NORESPONSE,
    STR_LIST_STAGE2_PROGRESS,
    STR_LIST_STAGE2_SUCCESS,
    STR_LIST_STAGE2_MISMATCH_FMT,
    STR_LIST_STAGE2_STALLED_FMT,
    STR_LIST_EMPTY,
    STR_LABEL_CAPTURE_INTERVAL,
    STR_LABEL_RESPONSE_INTERVAL,
    STR_LABEL_AUTO_IMAGE,     /* 2026-10-21 — 자동 노출/색(AGC·AEC·AWB 함께, 예전 AGC·AEC 두 줄을 대신함) */
    STR_LABEL_MAN_EXPOSURE,
    STR_LABEL_MAN_GAIN,
    STR_LABEL_MAN_AWB,
    STR_LABEL_MAN_AWB_R,
    STR_LABEL_MAN_AWB_G,
    STR_LABEL_MAN_AWB_B,
    STR_LABEL_XCLK,
    STR_CAPTURE_QUEUED_TOAST,
    STR_BTN_NOT_CONNECTED,       /* 2026-10-05 — 지금 촬영 자리: 연결 안 된 캠 */
    STR_FMT_CAPTURE_ON_WAKE,     /* 2026-10-05 — 잠든 캠 지금 촬영 안내, %u = 최대 대기 초(응답성) */
    STR_OPT_XCLK_LIST,
    STR_LABEL_SENS_MEASURE_INTERVAL,
    STR_OPT_SENS_MEASURE_INTERVAL_LIST,
    STR_BTN_APPLY,
    STR_CONFIG_APPLY_PROGRESS,
    STR_CONFIG_APPLY_STALLED,
    STR_TITLE_ERROR_LIST,
    STR_ERROR_LIST_EMPTY,
    STR_TITLE_WEB_QR,
    STR_MSG_WEB_QR_NO_IP,
    STR_LABEL_RESTART_DEVICE,
    STR_BTN_RESTART,
    STR_MSG_RESTART_CONFIRM,
    STR_OPT_CAPTURE_INTERVAL_LIST,
    STR_OPT_RESPONSE_INTERVAL_LIST,
    STR_LABEL_TIME,
    STR_BTN_SET_TIME,
    STR_TITLE_SET_TIME,
    STR_PANEL_DEV_LOG,   /* 2026-09-27 — 개발 로그 판넬 제목(예전 전력 로그) */
    /* 응답성 드롭다운 도움말(2026-08-10) — s_response_interval_values 순서와 반드시 같이
     * 맞출 것(ui_main.c) */
    STR_RESPONSE_HELP_0,  /* 1초=즉시 */
    STR_RESPONSE_HELP_1,  /* 3초=빠름 */
    STR_RESPONSE_HELP_2,  /* 10초=균형 */
    STR_RESPONSE_HELP_3,  /* 30초=절전 */
    STR_RESPONSE_HELP_4,  /* 30분=최대절전 */
    /* 적응형 반응시간(2026-08-10) — 마지막 사용자 조작 후 이만큼 조용해야 CAM에 SLEEP_NOW.
     * s_adaptive_response_values 순서와 반드시 같이 맞출 것(ui_main.c) */
    STR_LABEL_ADAPTIVE_RESPONSE,
    STR_OPT_ADAPTIVE_RESPONSE_LIST,
    STR_HELP_ADAPTIVE_RESPONSE,
    /* 절전상태 판넬 일시멈춤 단추(2026-08-10) */
    STR_BTN_PAUSE,
    STR_BTN_RESUME,
    /* 일반 로그 판넬 제목(2026-08-11) — 스크롤 안 되는 고정 타이틀 행(페이지 스크롤을
     * 잡기 위한 영역, ui_main.c) */
    STR_PANEL_GENERAL_LOG,
    /* 요약판넬 1~2번째줄(2026-08-21, 사용자 지시) — 웹 대시보드 URL / 여유메모리 상시표시 */
    STR_LABEL_WEB,
    STR_LABEL_MEMORY,
    /* 2026-09-10(사용자 설계 — SD Storage 상시표시, Memory 바로 아래 줄) —
     * "Storage[%(Remain MB)]: Picture xx(yy) / Measure zz(kk) / Total aa(bb)"
     * (Measure 라벨은 STR_LABEL_MEASURE_SHORT 재사용, 값 동일) */
    STR_LABEL_STORAGE,
    STR_LABEL_PICTURE,
    STR_LABEL_TOTAL,
    STR_MSG_STORAGE_CLEANUP,
    STR_LABEL_BATTERY,
    /* 네트워크 설정 행(2026-08-29) — 독립(AP)/종속(STA) 선택 + 우측 상태(IP 또는 SSID/찾기) */
    STR_LABEL_NETWORK,
    STR_NETWORK_MODE_AP,
    STR_NETWORK_MODE_STA,
    STR_BTN_FIND,
    STR_MSG_NETWORK_MODE_RESTART_CONFIRM,
    STR_TITLE_WIFI_SCAN,
    STR_MSG_WIFI_SCANNING,
    STR_MSG_WIFI_SCAN_EMPTY,
    STR_LABEL_WIFI_PASSWORD,
    STR_BTN_CONNECT,
    STR_MSG_WIFI_CONNECTING,
    STR_MSG_WIFI_CONNECT_FAILED,
    STR_MSG_WIFI_STAGE_DISCONNECTING,
    STR_MSG_WIFI_STAGE_AUTHENTICATING,
    STR_STATUS_NOT_CONNECTED,
    STR_STATUS_NO_AP,
    STR_STATUS_NO_CONNECTION,    /* 2026-10-05 — 상단바: STA인데 IP 없음(끊김·재연결 중) */
    STR_TAG_WIFI_CONNECTED,
    STR_BTN_RESCAN,
    STR_BTN_CLOSE,
    STR_MSG_WIFI_CREDENTIALS_RESTART_CONFIRM,
    STR_BTN_SHOW,
    STR_BTN_HIDE,
    /* 2026-09-04(사용자 설계: 웹 응답도 ui_str() 문구를 그대로 실어보냄, JS가 따로 문구를
     * 갖지 않게) — 연결/끊기/목록가져오기의 웹 완료문구. 연결성공은 STR_STATUS_PAIRED,
     * 사진 성공/실패는 STR_FETCH_DONE/STR_FETCH_FAILED를 그대로 재사용(이미 깔끔한 문구) */
    STR_CONNECT_FAILED,
    STR_DISCONNECT_SUCCESS,
    STR_LIST_FETCH_SUCCESS,
    STR_LIST_FETCH_FAILED,
    /* 2026-09-05(사용자 설계) — 상황판-측정기 판넬의 센서값 표시. 라벨/단위는 sensor_channel_
     * type_t enum 값 순서와 반드시 같이 맞출 것(ui_main.c의 channel 매핑 함수 참고) — 와이어엔
     * enum만 오가고, 사람이 읽을 텍스트는 여기 콘의 로컬 테이블에서만 나옴 */
    STR_CHAN_LABEL_TEMP_C,
    STR_CHAN_UNIT_TEMP_C,
    STR_CHAN_LABEL_HUMI_PCT,
    STR_CHAN_UNIT_HUMI_PCT,
    STR_CHAN_LABEL_CO2_PPM,
    STR_CHAN_UNIT_CO2_PPM,
    STR_CHAN_LABEL_NH3_PPM,   /* 암모니아(2026-09-06, 실물 센서 아직 없음) */
    STR_CHAN_UNIT_NH3_PPM,
    /* "%s %.1f%s (ID:%lu, Time: %02u:%02u:%02u)" — 라벨/값/단위/측정ID/시분초 순서 */
    STR_SENSOR_VALUE_ROW_FMT,
    STR_SENSOR_VALUE_PENDING,
    /* 2026-09-07 — CRC는 통과했지만 값 자체가 물리적으로 불가능(예: 이산화탄소 0ppm)할 때
     * 표시(제외 아님, node_hub_node_t.chan_invalid 참고) */
    STR_SENSOR_VALUE_INVALID,
    /* 통계탭 값 판넬(2026-09-06, 사용자 설계) — 항목/값/시간 테이블 + 페이지콘트롤 */
    STR_PANEL_STATS_PEAK,
    STR_STATS_PEAK_ROW_FMT,     /* "%s: 최대 %d.%02d%s / 최소 %d.%02d%s" */
    STR_STATS_PEAK_NO_DATA,
    STR_STATS_TABLE_HEADER_ITEM,
    STR_STATS_TABLE_HEADER_VALUE,
    STR_STATS_TABLE_HEADER_TIME,
    STR_STATS_TABLE_EMPTY,
    STR_STATS_PAGE_FMT,        /* "%lu / %lu" */
    STR_BTN_PREV_PAGE,
    STR_BTN_NEXT_PAGE,
    /* 2026-09-07(통계탭 레이아웃 재설계, 사용자 설계) — 구 "최대/최소 판넬"을 "개괄(Overview)"
     * 판넬로 교체, 2줄+좌우 서브판넬 구조. STR_PANEL_STATS_PEAK/STATS_PEAK_ROW_FMT/
     * STATS_PEAK_NO_DATA는 이제 안 씀(대체됨, 삭제는 안 함 — 되돌릴 경우 대비) */
    STR_PANEL_STATS_OVERVIEW,        /* "개괄" / "Overview" */
    STR_STATS_SCALE_OPTIONS,         /* 드롭다운 옵션 목록(줄바꿈 구분): 1시간/12시간/1일/3일/1주 */
    /* "%s X%d.%02d%s N%d.%02d%s A%d.%02d%s" — 라벨 Max/Min/Average 약자(X/N/A) 표기 */
    STR_STATS_OVERVIEW_ROW_FMT,
    STR_STATS_OVERVIEW_NO_DATA,
    STR_BTN_JUMP_PREV10,
    STR_BTN_JUMP_NEXT10,
    STR_BTN_DELETE_STATS,
    STR_CONFIRM_DELETE_STATS,
    STR_LABEL_GRAPH_PLACEHOLDER,
    /* 2026-09-08(사용자 설계 — 연결 기능 주화면 이관) */
    STR_BTN_DISCONNECT,
    STR_LABEL_ALIAS,
    STR_LABEL_CONNECTED,
    STR_LABEL_PENDING,
    STR_LABEL_AUTO_CONNECT_KNOWN,
    STR_LABEL_AUTO_CONNECT_NEW,
    STR_LABEL_MEASURE_SHORT,  /* Sensor 연결됨 행의 짧은 측정주기 라벨("측정 주기"보다 짧게) */
    /* 2026-09-09(사용자 지적 — "E0007 과 그 뒤의 깨진 글자") — 에러코드 목록 팝업(cb_logo_
     * warning_tap)의 설명 문구. 예전엔 ui_log.c의 s_err_table이 하드코딩 한글만 갖고
     * 있었고(영문화 작업에서 빠뜨림), 게다가 코드 4개가 테이블에 아예 없어서(1006/4005/
     * 5007/5008) "알 수 없는 에러"로 폴백 — 비트맵 폰트엔 한글 글리프가 없어 깨져 보였음.
     * ui_log.h의 UI_ERR_* 순서와 1:1 대응, ui_main.c의 err_code_to_desc_str()가 매핑 */
    STR_ERR_DESC_RECV_BUF_ALLOC,
    STR_ERR_DESC_PANEL_BUF_ALLOC,
    STR_ERR_DESC_STA_CRED_ALLOC,
    STR_ERR_DESC_NOT_PAIRED,
    STR_ERR_DESC_TX_QUEUE_FULL,
    STR_ERR_DESC_CHUNK_MISSING,
    STR_ERR_DESC_CRC_MISMATCH,
    STR_ERR_DESC_DECODE_FAIL,
    STR_ERR_DESC_CAPTURE_FAILED,
    STR_ERR_DESC_CAPTURE_NORESPONSE,
    STR_ERR_DESC_AUTO_CAPTURE_GAVEUP,   /* 2026-10-22 */
    STR_ERR_DESC_FONT_FILE_MISSING,
    STR_ERR_DESC_FONT_BUF_ALLOC,
    STR_ERR_DESC_FONT_FILE_OPEN,
    STR_ERR_DESC_FONT_CREATE,
    STR_ERR_DESC_HTTPD_START,
    STR_ERR_DESC_RTC_SET_FAILED,
    STR_ERR_DESC_CONFIG_FILE_MISMATCH,
    STR_ERR_DESC_SD_MOUNT_FAILED,
    STR_ERR_DESC_UNKNOWN,  /* 테이블에 없는 코드용 폴백(원래 있었으면 안 되는 상황) */
    STR_WARN_DESC_SD_BAD_ENTRY,
    STR_WARN_DESC_BACKUP_DUE,    /* 2026-10-15(SD 개선 5단계) */
    STR_WARN_DESC_SD_NOT_DUAL,       /* 2026-10-22(듀얼 파티션) */
    STR_WARN_DESC_SD_VOL_REPAIRED,
    STR_WARN_DESC_SD_VOL_FAILED,
    STR_WARN_DESC_UNKNOWN,
    /* 2026-09-10(SD 신뢰성 재설계, [[project_cntl_sd_reliability_redesign_2026_09_10]]) —
     * 주화면 SD 상태 라벨(짧은 문구) + 탭해서 여는 상태팝업(긴 설명) + 재연결/포맷 버튼과
     * 그 결과 안내 */
    STR_STATUS_SD_UNMOUNTED,
    STR_STATUS_SD_EJECTED,          /* 2026-10-23 — SD 꺼냄 */
    STR_MSG_SD_EJECT_CONFIRM,
    STR_MSG_SD_EJECT_DONE,
    STR_MSG_SD_EJECT_FAIL,
    STR_MSG_SD_EJECTING,            /* 2026-10-23 — 진행 중 팝업 */
    STR_MSG_SD_REMOUNTING,
    STR_BTN_SD_RECONNECT,
    STR_BTN_SD_FORMAT,
    STR_MSG_SD_FORMAT_CONFIRM,
    STR_MSG_SD_RECONNECT_OK,
    STR_MSG_SD_RECONNECT_FAIL,
    STR_MSG_SD_FORMAT_OK,
    STR_MSG_SD_FORMAT_FAIL,
    /* 2026-09-11(상태아이콘/토스트 통합, 통계팝업 차단) */
    STR_ERR_DESC_SD_IO_FAIL,
    STR_ERR_DESC_TOUCH_INIT_FAIL,     /* 2026-10-01 — 5010, 예전엔 설명 매핑이 없어 "Unknown error"로 보였음 */
    STR_ERR_DESC_BRIDGE_NORESPONSE,   /* 2026-10-01 — 5011, 같은 이유 */
    STR_ERR_DESC_CAN_BUS_OFF,         /* 2026-10-02 — 5012 */
    STR_ERR_DESC_CAN_TX_STUCK,        /* 2026-10-02 — 5013 */
    STR_ERR_DESC_BRIDGE2_NORESPONSE,  /* 2026-10-18 — 5014 */
    STR_WEB_LOCK_MSG,                 /* 2026-10-03(할 일 AD) — 웹 접속 중 콘 잠금 화면 */
    STR_WEB_LOCK_TAKEOVER,
    STR_RESTORE_LOCK_MSG,             /* 2026-10-22 — 빈 SD에 측정 기록을 다시 옮기는 동안 잠금 화면 */
    STR_MSG_STATS_BLOCKED_SD_FAIL,
    /* 2026-09-11(에러목록 팝업 행별 재설계 — 지우기 버튼) */
    STR_BTN_DISMISS,
    /* 2026-09-11(사용자 지시 — "SD:" 접두어는 기본색, 나머지는 빨강). "SD:" 자체는 고유
     * 명사류라 번역 테이블 없이 하드코딩, 이건 그 뒤에 붙는 메시지 부분만 */
    STR_STATUS_SD_IO_ERROR_MSG,
    /* 2026-09-11(재설계 — 사용자 지시: "단순 재시도만으론 무한루프... Resolve 누르면
     * 포맷할지 재마운트할지 묻는 팝업") — 5008/5009 행 공용 버튼 + 그 선택팝업 제목 */
    STR_BTN_SD_RESOLVE,
    STR_TITLE_SD_RESOLVE,
    /* 2026-09-15(사용자 설계 — 부위/정밀도 그룹핑) — 공기/Agar/가스 3군 Overview+그래프 공용 */
    STR_OVERVIEW_AIR_TEMP,       /* "공기 온도" / "Air Temperature" */
    STR_OVERVIEW_AIR_HUMI,       /* "공기 습도" / "Air Humidity" */
    STR_OVERVIEW_AGAR_TEMP,      /* "Agar 온도" / "Agar Temperature" */
    STR_PRECISION_PRECISE,       /* "정밀" / "Precise" */
    STR_PRECISION_BASIC,         /* "간이" / "Basic" */
    STR_AGAR_BLENDED,            /* "혼합" / "Blended" */
    STR_VIEW_GROUP_AIR,          /* 그래프 그룹 세그먼트 버튼: "온습도" / "Air" */
    STR_VIEW_GROUP_AGAR,         /* "Agar" / "Agar" */
    STR_VIEW_GROUP_GAS,          /* "가스" / "Gas" */
    STR_VIEW_GROUP_TEMP,         /* 2026-10-23 — 그래프 온도 묶음(공기 온습도 + 배지): "온도" / "Temp" */
    /* 2026-09-15(사용자 지시 — 센서 판넬 행 압축: "Measure 10S => M 10S, Battery xxxx ->
     * Bat xx%") — 기존 STR_LABEL_MEASURE_SHORT/STR_LABEL_BATTERY는 다른 화면(저장공간
     * 정리 팝업 등)에서도 쓰여서 그대로 두고, 이 행 전용으로 더 짧은 버전을 새로 둠 */
    STR_LABEL_MEASURE_TINY,      /* "측정" / "M" */
    STR_LABEL_BATTERY_TINY,      /* "Bat" / "Bat" */
    /* 2026-09-18(사용자 지시 — 캠 대시 행에 촬영주기/AGC/AEC 표시, 센스 M/Bat과 동일한 짧은
     * 태그 패턴) */
    STR_LABEL_CAPTURE_TINY,      /* "촬영" / "P" (Take Picture/Period) */
    STR_LABEL_IMG_AUTO_TINY,     /* 2026-10-21 — 카메라 요약: 자동 노출/색 */
    STR_LABEL_IMG_MANUAL_TINY,   /* 2026-10-21 — 카메라 요약: 수동 */
    STR_BTN_RECORD,              /* 통계 팝업 제목바에서 Record 팝업을 여는 버튼: "기록 보기" / "View Record" */
    STR_TITLE_RECORD,            /* Record 팝업 제목: "기록" / "Record" */
    STR_LABEL_PERIOD,            /* Scale 드랍다운 왼쪽 라벨: "기간:" / "Period:" */
    /* 2026-09-15(사용자 지시 — "SD: [%(Remain MB)]가... 좋은 표현이 있을까?" -> "SD: [Used
     * % (MB free)]") — SD 상태 라인의 범례(각 카테고리 뒤에 오는 "pct(remainMB)" 형식을
     * 설명하는 고정 텍스트, 실제 숫자 아님) */
    STR_LABEL_STORAGE_LEGEND,
    STR_MSG_SD_RESOLVE_GUIDE,
    STR_LABEL_BACKUP,            /* 2026-10-15(SD 개선 5단계) — 웹 Summary 백업 줄(마지막 백업 날짜) */
    STR_BTN_STATS_BACKUP,
    STR_BTN_STATS_RESTORE,
    STR_MSG_RESTORE_CONFIRM,
    STR_MSG_RESTORE_RUNNING,
    STR_MSG_RESTORE_DONE,        /* %u 추가, %u 중복 */
    STR_MSG_RESTORE_FAIL,        /* %s 이유 */
    STR_LABEL_BACKUP_NEVER,
    STR_BTN_BACKUP,              /* 2026-10-16 — 웹 통계 머리줄 [백업] 및 백업 화면(웹앱 저장소·내보내기·가져오기) */
    STR_BTN_EXPORT,
    STR_BTN_IMPORT,
    STR_BTN_DELETE,
    STR_FMT_BACKUP_STATUS,       /* %u 개수, %u 최대 */
    STR_LABEL_BACKUP_LIST_EMPTY,
    STR_MSG_BACKUP_LOCAL_NOTE,
    STR_MSG_BACKUP_SAVED,        /* %u 개수 */
    STR_MSG_BACKUP_BAD_FILE,
    STR_MSG_BACKUP_DELETE_CONFIRM,    /* 2026-10-15(SD 개선 4단계) — SD 조치 팝업 안내(%u = SD로 아직 안 옮긴 측정값 수, 웹도 같은 틀) */
    STR_LABEL_FLASH,             /* 2026-10-15 — Summary 내부 플래시 줄 제목 */
    STR_FMT_FLASH_USAGE,         /* 2026-10-15 — 앱/데이터(통계·기타·여유), %s 7개(웹도 같은 틀) */    /* "[사용 %(여유 MB)]" / "[Used % (MB free)]" */

    /* 2026-09-16(SR/Power Control, 사용자 설계 대화) */
    STR_PANEL_POWER_CONTROL,     /* 주화면 판넬 제목/팝업 제목: "전원제어" / "Power Control" */
    STR_RELAY_DEFAULT_NAME_FMT,  /* Alias 미지정 시 기본표시(snprintf용): "릴레이 %d" / "Relay %d" */
    /* 2026-10-18(보릴 6단계) — 원격릴레이(보일러, 무선) */
    STR_RELAY_REMOTE_NAME,          /* 원격릴레이 기본 이름(별명 없을 때) */
    STR_RELAY_REMOTE_PENDING,       /* 명령을 보냈고 보릴의 확인을 기다림 */
    STR_RELAY_REMOTE_DISCONNECTED,  /* 보릴이 없거나 연결 끊김 */
    STR_LABEL_REMOTE_FAILSAFE,      /* 팝업: 통신이 끊기면 이 시간 뒤 끔 */
    STR_OPT_REMOTE_FAILSAFE_LIST,   /* 10분/30분/1시간 */
    /* 2026-10-18 — 요약의 브릿지 줄: "브릿지1: CH 9, 정상 | 브릿지2: CH 13, 정상" */
    STR_FMT_BRIDGE_ITEM,            /* "브릿지%u: CH %u, %s" — 채널 모르면 CH 칸 대신 상태만(STR_FMT_BRIDGE_ITEM_NOCH) */
    STR_FMT_BRIDGE_ITEM_NOCH,       /* "브릿지%u: %s" */
    STR_BRIDGE_STATE_OK,
    STR_BRIDGE_STATE_SETTING,
    STR_BRIDGE_STATE_NORESP,
    STR_BRIDGE_STATE_ABSENT,
    STR_BRIDGE_STATE_CANERR,
    STR_STATUS_RELAY_ON,         /* "On" / "On" */
    STR_STATUS_RELAY_OFF,        /* "Off" / "Off" */
    STR_RELAY_NOT_CONFIGURED,    /* 주화면 요약칸: 아직 Apply 전(configured=false)일 때 표시(2026-09-17) */
    STR_MSG_RELAY_VALUE_CLAMPED, /* Fine/Basic 전환 등으로 값이 센서 범위를 벗어나 자동 조정됐을 때 토스트(2026-09-18) */
    STR_LABEL_MANUAL_MODE,       /* Manual On/Off 스위치 라벨(2026-09-18): "수동" / "Manual" */
    STR_TITLE_WARNING,           /* Override 확인팝업 제목(2026-09-18, 노란색): "경고" / "Warning" */
    STR_MSG_OVERRIDE_WARNING,    /* Override 확인팝업 경고문 1행(2026-09-18) */
    /* 2026-10-03(사용자 결정 — 문장은 언어별 어순, 입력 칸은 같게) — 예전 "Do you want to override as [On] or [Off]?" 조각
     * (PREFIX/OR)은 선택 칸이 문장 안에 끼어 어순을 못 맞춰서 없앰. 경고문 아래에 [켬][끔] 선택 칸만 둠 */
    STR_MSG_OVERRIDE_ON_SUMMARY, /* 주화면 요약: "On by manual override" (2026-09-18) */
    STR_MSG_OVERRIDE_OFF_SUMMARY, /* 주화면 요약: "Off by manual override" (2026-09-18) */
    STR_LABEL_CHAN_TYPE,         /* "측정 항목:" / "Channel:" */
    STR_OPT_CHAN_TYPE_LIST,      /* 드랍다운 옵션(줄바꿈 구분): "온도\n이산화탄소" / "Temperature\nCO2" */
    STR_LABEL_SOURCE_KIND,       /* "기준 소스:" / "Source:" */
    STR_OPT_SOURCE_KIND_LIST,    /* "그룹\n특정 장치" / "Group\nSpecific device" */
    STR_LABEL_SOURCE_STAT,       /* "통계:" / "Statistic:" */
    STR_OPT_SOURCE_STAT_LIST,    /* "평균\n최대\n최소" / "Average\nMax\nMin" */
    STR_LABEL_PRECISION,         /* "정밀도:" / "Precision:" */
    STR_OPT_PRECISION_LIST,      /* "정밀\n간이" / "Fine\nBasic" */
    STR_LABEL_SOURCE_DEVICE,     /* "장치:" / "Device:" */
    STR_LABEL_DIRECTION,         /* "방향:" / "Direction:" */
    STR_OPT_DIRECTION_LIST,      /* "오르면 On\n내리면 On" / "On when rising\nOn when falling" */
    STR_LABEL_ON_THRESHOLD,      /* "On 임계값:" / "On threshold:" */
    STR_LABEL_OFF_THRESHOLD,     /* "Off 임계값:" / "Off threshold:" */
    STR_LABEL_MIN_HOLD,          /* "최소 유지:" / "Min hold:" (2026-09-18: 드랍다운 전환, 단위는 옵션 텍스트에) */
    STR_OPT_MIN_HOLD_LIST,       /* 드랍다운 옵션(2026-09-18): "30초\n1분\n3분\n5분" / "30S\n1M\n3M\n5M" */
    STR_OPT_TREND_SAMPLE_LIST,   /* 드랍다운 옵션(2026-09-18): "3\n5\n10" / "3\n5\n10" */
    STR_LABEL_TREND_ENABLE,      /* "추세 반영:" / "Trend:" */
    STR_LABEL_TREND_LOOKAHEAD,   /* "추세 예측(초):" / "Trend lookahead (sec):" */
    STR_MSG_NO_SOURCE_DEVICE,    /* 장치 소스인데 후보가 없을 때: "붙은 장치 없음" / "No device available" */

    /* 2026-09-16(SR 팝업 재설계 — "공학 관점에선 좋은데 사용자 관점에선 쓰기 힘들어") —
     * 문장형 골격 + AI On/Off 토글 */
    STR_LABEL_AI_MODE,           /* "AI:" / "AI:" */
    STR_OPT_RISE_FALL_LIST,      /* 문장 골격 Y칸: "오르면\n내리면" / "Rises\nFalls" */
    STR_OPT_TURN_ACTION_LIST,    /* 문장 골격 Z칸: "켜\n꺼" / "Turns On\nTurns Off" */
    STR_SENTENCE_ARROW,          /* Y칸과 Z칸 사이: "→" / "→" */
    STR_LABEL_CENTER,            /* "기준값:" / "Center:" */
    STR_LABEL_MARGIN,            /* "오차(±):" / "Margin (±):" */
    STR_UNIT_TEMP,                /* "도" / "°C" */
    STR_UNIT_CO2,                 /* "ppm" / "ppm" */
    STR_LABEL_BASED_ON,          /* "기준:" / "Based on:" (예전 STR_LABEL_SOURCE_KIND 대체) */
    STR_OPT_BASEDON_LIST,        /* "그룹\n장치" / "Group\nDevice" */
    STR_OPT_GROUP_CHOICE_TEMP_LIST, /* "공기 온도(기본)\n공기 온도(정밀)\nAgar 온도" / "Air T (Basic)\nAir T (Fine)\nAgar" */
    STR_LABEL_TREND_WINDOW,      /* "판단횟수:" / "Trend samples:" (2026-09-17: 초 대신 측정횟수 기준) */

    /* 2026-09-17(사용자 재작성 — "Turn On if Temperature Up to [값] +/- [오차] [단위]") */
    /* 2026-10-03(사용자 결정) — 릴레이 팝업 입력 칸은 언어와 상관없이 같은 배치(줄 이름 + 칸): 동작 / 항목 / 조건.
     * 예전 문장형("Turn [On] if [Temperature] [Up to] ...")은 한국어 어순과 안 맞아 없앰(TURN/IF 문구 제거) */
    STR_LABEL_RELAY_ACTION,      /* "동작:" / "Action:" */
    STR_LABEL_RELAY_ITEM,        /* "항목:" / "Item:" */
    STR_LABEL_RELAY_CONDITION,   /* "조건:" / "Condition:" */
    /* 주화면 요약 문장 — 언어별 어순 틀. {act} {item} {dir} {value}를 채움(콘·웹 공용) */
    STR_FMT_RELAY_SUMMARY,
    /* 2026-10-09 — 릴레이 타이머(할 일 AG) */
    STR_LABEL_RELAY_MODE,             /* 2026-10-09(사용자 설계) — 강제가 꺼졌을 때의 방식 */
    STR_OPT_RELAY_MODE_LIST,          /* 미설정 / 타이머 / 센서 AI / 센서 수동(2026-11-12 — 강제를 뺌) */
    STR_OPT_OVERRIDE_LIST,            /* 2026-11-12 — 강제 칸: 해제 / 켬 / 끔 */
    STR_RELAY_CHOOSE_CHAN,            /* 2026-11-12 — 센서 조건을 처음 정할 때 채널 칸 안내("선택") */
    STR_LABEL_TIMER_ON,
    STR_LABEL_TIMER_OFF,
    STR_LABEL_DAY_NIGHT,
    STR_LABEL_DAY_START,
    STR_LABEL_NIGHT_START,
    STR_LABEL_DAY_ON,
    STR_LABEL_DAY_OFF,
    STR_LABEL_NIGHT_ON,
    STR_LABEL_NIGHT_OFF,
    STR_DUR_UNITS,                    /* "시간\n분\n초" — 시간 길이 표시 단위 */
    STR_FMT_RELAY_TIMER_SUMMARY,      /* {on} {off} */
    STR_FMT_RELAY_TIMER_DN_SUMMARY,   /* {on} {off} {non} {noff} */
    STR_LABEL_MANUAL_RELEASE,
    STR_OPT_MANUAL_RELEASE_LIST,
    STR_SENTENCE_PLUSMINUS,      /* Center/Margin 값 사이: "+/-" / "+/-" */
    STR_UNIT_HUMI,                /* 습도 단위(향후 채널 추가용): "%" / "%" */
    /* 2026-09-17(주화면 Power Control 행 요약용 — "Turn On if Temperature Up to 30.0") —
     * STR_OPT_CHAN_TYPE_LIST/STR_OPT_RISE_FALL_LIST는 드랍다운용 "\n" 결합 문자열이라
     * 요약 문장에 한 단어만 꺼내 쓰기 어려워 별도로 둠 */
    STR_CHANNEL_NAME_TEMP,       /* "온도" / "Temperature" */
    STR_CHANNEL_NAME_CO2,        /* "이산화탄소" / "CO2" */
    STR_DIRECTION_NAME_UPTO,     /* "도달" / "Up to" */
    STR_DIRECTION_NAME_BELOW,    /* "미만" / "Below" */

    /* 2026-09-18(팝업 타이틀바 컨벤션 — 종류/타이틀문구/색상/버튼 표) */
    STR_TITLE_CONFIRM,           /* 파랑/흰색, 버튼 OK/Cancel: "확인" / "Confirm" */
    STR_TITLE_SETTING,           /* 파랑/흰색, 버튼 OK/Cancel: "설정" / "Setting" */
    STR_TITLE_NOTICE,            /* 파랑/흰색(경고색일 수도 있음), 버튼 Close만: "알림" / "Notice" */
    STR_TITLE_PROGRESS,          /* 파랑/흰색, 버튼 Cancel만: "진행 중" / "In Progress" */

    /* 2026-09-18(사용자 지시 — "설정에서 로그를 시스템 판넬에 넣어. Log 공백 View 단추 형식으로") */
    STR_BTN_VIEW,                /* 시스템 판넬의 로그 행 버튼: "보기" / "View" */

    /* 2026-09-28(사용자 설계 — 페어링 구성 강제) → 2026-10-28(고정 자리 — sensor_registry.h) */
    STR_STATUS_QUOTA_FULL,       /* 대기 목록 상태: 자리의 기기가 연결돼 있음 "상한 초과" / "Limit reached" */
    STR_STATUS_CHOOSE,           /* 대기 목록 상태: 대치/신규를 골라야 함 */
    STR_PENDING_AS_WAS,          /* 2026-10-27 — 대기 목록: 접속한 적 있는 기기 "이전:" / "As was" + 별명 */
    STR_PENDING_NEW,             /* 2026-10-27 — 대기 목록: 처음 보는 기기 "새 장치" / "Newly incoming" */
    STR_TITLE_SLOT,              /* 대치 팝업 제목 */
    STR_MSG_SLOT_REPLACE_FMT,    /* %s=새 기기, %s=기존 자리 */
    STR_MSG_SLOT_ASK_FMT,        /* %s=새 기기 */
    STR_MSG_SLOT_ASK_ONLY_FMT,   /* 2026-11-14 — 빈 자리가 없을 때(신규 없음), %s=새 기기 */
    STR_MSG_UNIT_ASK_FMT,        /* 2026-11-14 — 배지보드(기기 단위), %s=새 기기 */
    STR_MSG_UNIT_ASK_ONLY_FMT,   /* 2026-11-14 — 배지보드, 빈 위치가 없을 때 */
    STR_GRAPH_CAT_TH,            /* 2026-11-14(사용자 설계 — 그래프 보기) — 1단 묶음 단추 */
    STR_GRAPH_KIND,              /* 종류별 */
    STR_GRAPH_DEVICE,            /* 기기별 */
    STR_GRAPH_AIRT,              /* 공기 온도(단추·선 이름) — 2026-11-14 사용자 결정 "T" */
    STR_GRAPH_AIRH,              /* 공기 습도 */
    STR_GRAPH_AGART,             /* 배지 온도(단추) */
    STR_GRAPH_AGAR,              /* 배지(평균선 이름) */
    STR_GRAPH_AGAR_FMT,          /* 배지 온도 번호(보드 안) */
    STR_GRAPH_AVG_FMT,           /* 평균선 이름 */
    STR_HINT_ALIAS_LEN,          /* 2026-11-14(사용자 결정) — 콘 별명 입력 안내 */
    STR_HINT_ALIAS_LEN_WEB,      /* 웹 별명 입력 안내(한글 입력 가능) */
    STR_LABEL_ALIAS_PREVIEW,     /* 웹 — 콘 화면에 보일 글자 미리보기 */
    STR_MSG_ALIAS_TOO_LONG,      /* 별명 길이 넘침 */
    STR_MSG_SLOT_REPLACE_LIVE_FMT, /* %s=연결된 기존 자리 */
    STR_BTN_REPLACE,
    STR_BTN_NEW,
    STR_SLOT_LIVE,               /* 자리 상태: 연결됨 */
    STR_SLOT_NOT_LIVE,           /* 자리 상태: 연결 없음 */
    STR_CAM_SLOT_FMT,            /* 캠 자리 이름, %u=1..2 */
    STR_BTN_FORGET,              /* 기기 팝업: 완전히 지우기 */
    STR_MSG_FORGET_CONFIRM_FMT,  /* %s=기기 또는 자리 */
    STR_LABEL_SLOTS,             /* 설정: 자리 목록 행 */
    STR_TITLE_SLOTS,             /* 자리 목록 팝업 제목 */
    STR_SLOTS_EMPTY,             /* 자리 목록이 비었음 */
    STR_CAMERA_POPUP_LOADING,    /* 카메라 팝업을 연 직후 */
    STR_CAMERA_POPUP_NONE,       /* 연결된 적 있는 카메라도, 사진도 없음 */
    STR_AGAR_SLOT_FMT,           /* 기기 없는 Agar 슬롯 이름, %d=1..3 */
    STR_LABEL_SCREEN_OFF,        /* 2026-09-29 — 설정: 화면 자동 꺼짐 */
    STR_OPT_SCREEN_OFF_LIST,     /* 2026-09-29 — Off/1분/5분/10분(ui_main.c s_screen_off_values와 같은 순서) */
    STR_BTN_CALIB_RESET,         /* 2026-10-13 — 센서 팝업(SCD41) 보정 초기화 버튼 */
    STR_MSG_CALIB_RESET_CONFIRM, /* 2026-10-13 — 위 확인 문구 */
    STR_MSG_CALIB_RESET_QUEUED,  /* 2026-10-13 — 요청을 넣은 뒤 안내 */
    STR_LABEL_LIGHT_TEST,        /* 2026-09-29 — 카메라 팝업 조명 시험 스위치: "조명 테스트" / "Light Test" */
    STR_FMT_LIGHT_OFF_IN,          /* 2026-11-23 — 조명 테스트 남은 시간 */
    /* 2026-11-18(사용자 결정) — 브릿지 번호를 콘이 정함 */
    STR_TITLE_BRIDGE_NEW,        /* 모르는 브릿지 팝업 제목 */
    STR_MSG_BRIDGE_ASK_FMT,      /* %s = MAC */
    STR_BTN_BRIDGE_1,            /* 브릿지1 = 실내 안테나(재브) */
    STR_BTN_BRIDGE_2,            /* 브릿지2 = 실외 안테나(보브) */
    STR_TITLE_BRIDGE,            /* 브릿지 줄을 누른 팝업 제목 */
    STR_MSG_BRIDGE_INFO_FMT,     /* %u 번호, %s 안테나, %s MAC, %s 상태 */
    STR_BRIDGE_ANT_IN,
    STR_BRIDGE_ANT_OUT,
    STR_BTN_BRIDGE_REASSIGN,
    STR_MSG_BRIDGE_REASSIGN_CONFIRM,
    /* 2026-11-18(사용자 결정) — 전력 제어 = 로컬 + 원격(여러 대) */
    STR_RELAY_REMOTE_NAME_FMT,   /* 원격 자리 기본 이름, %d = 자리 번호 */
    STR_POWER_LOCAL,
    STR_POWER_REMOTE,
    /* 2026-11-23(사용자 결정 — PIN: 콘 화면 잠금 + 웹 로그인, 숫자 4자리) */
    STR_LABEL_PIN,               /* 설정 시스템 그룹 PIN 행 */
    STR_PIN_STATE_SET,           /* 행 오른쪽 상태 — 정해짐 */
    STR_BTN_PIN_CHANGE,
    STR_PIN_TITLE_UNLOCK,        /* PIN 입력판 제목 — 잠금 풀기 */
    STR_PIN_TITLE_SETUP,         /* 처음 등록 */
    STR_PIN_TITLE_CONFIRM,       /* 같은 PIN 한 번 더 */
    STR_PIN_TITLE_CURRENT,       /* 바꾸기 — 지금 PIN */
    STR_PIN_TITLE_NEW,           /* 바꾸기 — 새 PIN */
    STR_PIN_SETUP_WARN,          /* 처음 등록 — 반드시 기억하라는 경고 */
    STR_PIN_WRONG,
    STR_PIN_MISMATCH,
    STR_PIN_WAIT,                /* 너무 많이 틀림 — 1분 기다림 */
    STR_PIN_SAVE_FAIL,
    STR_MSG_PIN_SET,             /* 처음 등록 끝 */
    STR_MSG_PIN_CHANGED,
    STR_LOCKED_HINT,             /* 잠긴 화면 아래쪽 안내 */
    STR_LABEL_AUTO_LOCK,
    STR_OPT_AUTO_LOCK_LIST,      /* 끄기/1/5/10/30분(ui_main.c s_auto_lock_values와 같은 순서) */
    STR_PIN_FORGOT,              /* 2026-11-23 — PIN 복구 키 */
    STR_PIN_TITLE_RECOVER,
    STR_PIN_RECOVER_INFO,
    STR_PIN_RECOVER_NONE,
    STR_PIN_RECOVER_WRONG,
    STR_FMT_PIN_RECOVER_WAIT,
    STR_PIN_RECOVER_DONE,
    STR_QR_HOW,                  /* 2026-11-23 — 웹 접속 QR 팝업: 맨 위 안내 */
    STR_QR_REMOTE,               /* QR 아래 — 서버 연결(원격 웹앱) */
    STR_QR_LOCAL_STA,            /* 공유기 O, 서버 X(현장 주소) */
    STR_QR_LOCAL_AP,             /* 콘 AP(현장 주소) */
    STR_WEB_LOCAL,               /* 2026-12-01 — System 판넬 웹 주소 줄: 로컬 링크 */
    STR_WEB_NET,                 /* 인터넷 링크(서버 연결) */
    STR_WEB_NET_OFF,             /* 인터넷 연결 안 됨(누를 수 없음) */

    STR_COUNT,
} ui_str_id_t;

/* /assets/settings.bin에서 저장된 언어값을 불러옴 — app_main()에서 fs_init() 이후,
 * UI 생성 전에 한 번 호출. 파일이 없으면 기본값(UI_LANG_KO) 유지. */
void        ui_lang_load(void);

/* 현재 언어를 바꾸고 즉시 /assets/settings.bin에 저장 — 다른 영구 저장할 설정값도
 * 이 파일에 같은 패턴(load/set 쌍)으로 추가하면 됨 */
void        ui_lang_set(ui_lang_t lang);
ui_lang_t   ui_lang_get(void);
const char *ui_str(ui_str_id_t id);

#ifdef __cplusplus
}
#endif
