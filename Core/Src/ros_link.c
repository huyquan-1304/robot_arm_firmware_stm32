#include "ros_link.h"
#include "joint.h"
#include "home.h"
#include "wrist.h"
#include "zdt_x42s.h"
#include "cmd_uart.h"
#include "uart_rx.h"
#include "link.h"
#include "base_link.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

#ifndef USE_SERVO
#define USE_SERVO 1
#endif
#if USE_SERVO
#include "servo.h"
#endif

extern UART_HandleTypeDef huart1;   /* do CubeMX tao trong main.c */

/* ===================== THONG SO ===================== */
#define ROS_CYCLE_MS         20u     /* chu ky gui lenh / doc vi tri / gui STATE (50 Hz) */
#define ROS_WATCHDOG_MS     500u     /* dang chay ma qua lau khong co CMD_JOINT thi dung */
#define ROS_MODE_TIMEOUT_MS 3000u    /* qua lau khong co goi nao thi tro lai console */

/* ===================== GIAO THUC ===================== */
#define HDR0 0xAAu
#define HDR1 0x55u

#define T_CMD_JOINT    0x01u
#define T_CMD_ENABLE   0x02u
#define T_CMD_ESTOP    0x03u
#define T_CMD_SET_ZERO 0x04u
#define T_CMD_PING     0x05u
#define T_CMD_HOME     0x06u
#define T_CMD_WRIST    0x07u   /* khop 5: int16 goc 0.1 do (little endian), gui khi goc thay doi */
#define T_CMD_MOVE     0x08u   /* buoc lon driver tu chay: T u16 ms | ta u16 ms | 4 x i32 (0.1 do), 12/12/2026 */
#define T_STATE        0x81u

#define LEN_CMD_JOINT  20u
#define LEN_CMD_WRIST  2u
#define LEN_CMD_MOVE   20u
#define LEN_CMD_MOVE2  22u     /* 17/12/2026: T u16 | ta u16 | td u16 (giam toc rieng) | 4 x i32 */
#define LEN_STATE      23u
#define MAX_PAYLOAD    32u

static uint16_t crc16_ccitt(const uint8_t *d, uint16_t n, uint16_t crc)
{
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (uint8_t i = 0; i < 8; i++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void     put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void     put_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)u; p[1] = (uint8_t)(u >> 8); p[2] = (uint8_t)(u >> 16); p[3] = (uint8_t)(u >> 24);
}
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int32_t  get_i32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* ===================== TRANG THAI ===================== */
static uint8_t  active = 0;          /* dang o che do ROS */
static uint8_t  arm_used = 0;        /* Pi da gui goi tay may (0x01..0x07): moi doc CAN va gui STATE tay */
static uint8_t  enabled = 0;         /* dang nhan lenh chuyen dong */
static uint16_t status = ROS_ST_NOT_HOMED;
static uint16_t last_seq = 0;

static uint32_t last_rx_tick = 0;    /* goi hop le gan nhat (bat ky loai) */
static uint32_t last_cmd_tick = 0;   /* CMD_JOINT gan nhat */
static uint32_t last_cycle_tick = 0;

static int32_t  cmd_x10[JOINT_COUNT];
static uint16_t cmd_servo_us = 0;
static uint8_t  have_new_cmd = 0;

static int32_t  pos_x10[JOINT_COUNT];  /* goc thuc doc tu encoder */
static uint8_t  flag_rr = 0;           /* doc co ket truc lan luot 1 khop moi chu ky */

/* Loi CAN thoang qua (1 frame hong, bus-off tu hoi phuc trong ~3 ms) khong bao CAN_ERROR ngay.
 * Chi bao khi loi lien tiep ROS_CAN_FAIL_LIMIT chu ky (3 x 20 ms = 60 ms). Lenh joint_stream loi
 * khong cap nhat dich trong joint.c, nen chu ky sau tu gui lai. */
#define ROS_CAN_FAIL_LIMIT 3u
static uint8_t  can_fail_streak = 0;

/* ===================== BUOC LON DRIVER TU CHAY (CMD_MOVE, 12/12/2026) =====================
 * Pi gui goc dich + T + ta mot lan. STM32 goi joint_move_timed: 4 driver tu chay hinh thang, cung toi noi.
 * Trong luc chay (bit MOVING) va sau khi toi (cho bat lai):
 *   - CMD_JOINT KHONG duoc dua xuong driver (lenh tung diem cua Pi bi tre ~0.1..0.2 s, chi gay lech),
 *     nhung van tinh la con song (watchdog) va van dieu khien servo kep.
 *   - CMD_PING cung tinh la con song (bridge gui PING khi lenh cua no lech vi tri thuc).
 *   - Watchdog 200 ms KHONG ap dung trong luc chay (Pi khung khong lam tay dung giua chung).
 * Toi noi (4 khop lech dich <= ROS_MOVE_ARRIVE_X10) thi het MOVING. Sau do CHI quay lai bam CMD_JOINT
 * khi lenh Pi gui da trung dich (<= ROS_MOVE_RESUME_X10 o ca 4 khop): khong giat ve lenh cu.
 * Qua T + ROS_MOVE_SLACK chua toi: dung tay, bao LIMIT (loi, bridge tu tat).
 * Lenh khong hop le (chua bat, vuot goc / toc do / gia toc): khong chay, bao MOVE_REJECT (khong phai loi). */
#define ROS_MOVE_ARRIVE_X10   5     /* 0.5 do */
#define ROS_MOVE_STILL_X10    1     /* 0.1 do: 2 lan doc lien tiep (20 ms) lech nhau khong qua muc nay = da dung han */
#define ROS_MOVE_RESUME_X10  10     /* 1.0 do */
#define ROS_MOVE_SLACK_MS   800u
static uint8_t  move_req = 0;
static uint16_t move_T_ms = 0, move_ta_ms = 0, move_td_ms = 0;
static int32_t  move_req_x10[JOINT_COUNT];
static uint8_t  move_active = 0;       /* driver dang tu chay */
static uint8_t  move_hold = 0;         /* da toi, cho lenh Pi trung dich */
static int32_t  move_target[JOINT_COUNT];
static uint32_t move_deadline = 0;
static uint32_t move_start = 0;
static uint32_t move_T = 0;
static int32_t  move_prev_pos[JOINT_COUNT];

static uint8_t  home_req = 0;          /* Pi vua gui CMD_HOME, chay o ros_link_task */
static uint8_t  homing = 0;            /* dang home */
static uint8_t  home_abort = 0;        /* Pi gui CMD_ESTOP trong luc home */
static uint32_t last_home_state_tick = 0;

/* ===================== GUI ===================== */
static void send_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint8_t f[4 + MAX_PAYLOAD + 2];
    f[0] = HDR0; f[1] = HDR1; f[2] = type; f[3] = len;
    if (len) memcpy(&f[4], payload, len);
    put_u16(&f[4 + len], crc16_ccitt(&f[2], (uint16_t)(2u + len), 0xFFFFu));
    link_ros_write(f, (uint16_t)(6u + len));   /* USB hoac UART, tuy duong Pi dang dung */
}

void ros_link_send(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (len > MAX_PAYLOAD) return;
    send_frame(type, payload, len);
}

static void send_state(uint8_t loop_ms)
{
    uint8_t p[LEN_STATE];
    put_u16(&p[0], last_seq);
    for (int i = 0; i < JOINT_COUNT; i++) put_i32(&p[2 + 4 * i], pos_x10[i]);
#if USE_SERVO
    put_u16(&p[18], servo_get_us());
#else
    put_u16(&p[18], 0);
#endif
    put_u16(&p[20], (uint16_t)(status | (enabled ? ROS_ST_ENABLED : 0u) | (homing ? ROS_ST_HOMING : 0u)));
    p[22] = loop_ms;
    send_frame(T_STATE, p, LEN_STATE);
}

/* ===================== XU LY LENH ===================== */
static void move_clear(void)
{
    move_req = move_active = move_hold = 0;
    status &= (uint16_t)~ROS_ST_MOVING;
}

static void stop_motion(void)
{
    joint_stop_all();     /* lenh FE: dung ngay, dong co van giu luc */
    wrist_stop();         /* khop 5 dung tai goc hien tai */
    enabled = 0;
    move_clear();
}

/* Tra ve 1 neu co khop doc loi (giu gia tri cu cho khop do) */
static uint8_t read_all_positions(void)
{
    uint8_t err = 0;
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        int32_t v;
        if (joint_read(n, &v) == JOINT_OK) pos_x10[n - 1] = v;
        else err = 1;
    }
    return err;
}

static void note_can_cycle(uint8_t err)
{
    if (err) {
        if (can_fail_streak < ROS_CAN_FAIL_LIMIT) can_fail_streak++;
        if (can_fail_streak >= ROS_CAN_FAIL_LIMIT) status |= ROS_ST_CAN_ERROR;
    } else {
        can_fail_streak = 0;
        status &= (uint16_t)~ROS_ST_CAN_ERROR;
    }
}

/* NOT_HOMED = con khop chua home bang cam bien (home.c) */
static void update_homed_flag(void)
{
    uint8_t all = 1;
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) if (!home_is_homed(n)) all = 0;
    if (all) status &= (uint16_t)~ROS_ST_NOT_HOMED;
    else     status |= ROS_ST_NOT_HOMED;
}

static void on_enable(uint8_t on)
{
    if (!on) { stop_motion(); return; }

    /* Chua home du 4 khop thi goc 0 chua dung voi URDF: khong cho chay */
    update_homed_flag();
    if (status & ROS_ST_NOT_HOMED) { enabled = 0; return; }

    (void)joint_enable(0, 1);
    if (read_all_positions()) {           /* khong bat khi chua doc du vi tri 4 khop */
        status |= ROS_ST_CAN_ERROR;
        enabled = 0;
        return;
    }
    can_fail_streak = 0;
    status &= (uint16_t)~ROS_ST_CAN_ERROR;

    /* Dich ban dau = vi tri thuc: lenh dau tien tu Pi chi lech rat it, khong giat */
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        joint_set_target(n, pos_x10[n - 1]);
        cmd_x10[n - 1] = pos_x10[n - 1];
    }
    status &= (uint16_t)~(ROS_ST_WATCHDOG | ROS_ST_ESTOP | ROS_ST_LIMIT | ROS_ST_MOVE_REJECT);
    move_clear();
    have_new_cmd  = 0;
    last_cmd_tick = HAL_GetTick();
    enabled = 1;
}

/* Diem 0 bang tay cho khop CHUA home bang cam bien. Khop da home thi bo qua,
 * tranh xoa offset do cam bien tiem can dat. */
static void on_set_zero(uint8_t mask)
{
    if (enabled) return;                  /* chi dat diem 0 khi dang dung */
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        if (!(mask & (1u << (n - 1)))) continue;
        if (home_is_homed(n)) continue;
        (void)joint_zero_here(n);
    }
}


static void handle_frame(uint8_t type, const uint8_t *p, uint8_t len)
{
    last_rx_tick = HAL_GetTick();
    if (!active) {
        active = 1;
        link_ros_bind();                   /* ROS chay tren duong vua nhan goi nay (USB hoac UART) */
        zdt_debug = 0;                     /* khong in frame CAN ra UART nua */
        enabled = 0;
        arm_used = 0;
        last_cycle_tick = HAL_GetTick();
        base_link_reset();                 /* xe: dung, TAT, bat dau gui STATE_BASE */
    }

    /* Goi cua xe 4 banh (0x10..0x12): xu ly o base_link.c, khong dong toi CAN */
    if (base_link_handle(type, p, len)) return;

    /* Goi dau tien cua tay may: tu day moi doc vi tri 4 khop qua CAN va gui STATE tay */
    if (!arm_used && type >= T_CMD_JOINT && type <= T_CMD_MOVE) {
        arm_used = 1;
        can_fail_streak = 0;
        note_can_cycle(read_all_positions());
    }

    switch (type) {
    case T_CMD_JOINT:
        if (len != LEN_CMD_JOINT) return;
        last_seq = get_u16(&p[0]);
        for (int i = 0; i < JOINT_COUNT; i++) cmd_x10[i] = get_i32(&p[2 + 4 * i]);
        cmd_servo_us  = get_u16(&p[18]);
        have_new_cmd  = 1;
        last_cmd_tick = HAL_GetTick();
        break;
    case T_CMD_ENABLE:
        if (len == 1 && !homing) on_enable(p[0]);
        break;
    case T_CMD_ESTOP:
        base_link_estop();                /* dung ca 4 banh */
        stop_motion();
        status |= ROS_ST_ESTOP;
        if (homing) home_abort = 1;
        break;
    case T_CMD_SET_ZERO:
        if (len == 1 && !homing) on_set_zero(p[0]);
        break;
    case T_CMD_HOME:
        if (!enabled && !homing) home_req = 1;   /* chay trong ros_link_task, khong chay trong bo tach khung */
        break;
    case T_CMD_MOVE:
        /* Chay o ros_link_task (gui CAN), o day chi ghi lai */
        if (len == LEN_CMD_MOVE) {                /* ban 12/12: giam toc = tang toc */
            move_T_ms  = get_u16(&p[0]);
            move_ta_ms = move_td_ms = get_u16(&p[2]);
            for (int i = 0; i < JOINT_COUNT; i++) move_req_x10[i] = get_i32(&p[4 + 4 * i]);
        } else if (len == LEN_CMD_MOVE2) {        /* 17/12: giam toc rieng */
            move_T_ms  = get_u16(&p[0]);
            move_ta_ms = get_u16(&p[2]);
            move_td_ms = get_u16(&p[4]);
            for (int i = 0; i < JOINT_COUNT; i++) move_req_x10[i] = get_i32(&p[6 + 4 * i]);
        } else {
            return;
        }
        move_req = 1;
        break;
    case T_CMD_WRIST:
        /* Chi nhan khi da home va dang enable: tranh servo nhay luc tay chua o tu the an toan */
        if (len == LEN_CMD_WRIST && enabled && !homing && !(status & ROS_ST_NOT_HOMED)) {
            int16_t w = (int16_t)get_u16(&p[0]);
            if (!wrist_move_x10(w)) status |= ROS_ST_LIMIT;
        }
        break;
    case T_CMD_PING:
        if (enabled && (move_active || move_hold)) last_cmd_tick = HAL_GetTick();
        break;
    default:
        break;
    }
}

/* ===================== BO TACH KHUNG ===================== */
typedef enum { S_IDLE, S_HDR1, S_TYPE, S_LEN, S_PAYLOAD, S_CRC0, S_CRC1 } rx_state_t;

static rx_state_t rs = S_IDLE;
static uint8_t    r_type, r_len, r_idx;
static uint8_t    r_buf[MAX_PAYLOAD];
static uint16_t   r_crc;

int ros_link_feed(uint8_t c)
{
    switch (rs) {
    case S_IDLE:
        if (c == HDR0) { rs = S_HDR1; return 1; }
        return 0;                                   /* byte cua console text */
    case S_HDR1:
        rs = (c == HDR1) ? S_TYPE : ((c == HDR0) ? S_HDR1 : S_IDLE);
        return 1;
    case S_TYPE:
        r_type = c; rs = S_LEN;
        return 1;
    case S_LEN:
        if (c > MAX_PAYLOAD) { rs = S_IDLE; return 1; }
        r_len = c; r_idx = 0;
        rs = r_len ? S_PAYLOAD : S_CRC0;
        return 1;
    case S_PAYLOAD:
        r_buf[r_idx++] = c;
        if (r_idx >= r_len) rs = S_CRC0;
        return 1;
    case S_CRC0:
        r_crc = c; rs = S_CRC1;
        return 1;
    case S_CRC1: {
        r_crc |= (uint16_t)c << 8;
        uint8_t hdr[2] = { r_type, r_len };
        uint16_t crc = crc16_ccitt(hdr, 2, 0xFFFFu);
        crc = crc16_ccitt(r_buf, r_len, crc);
        if (crc == r_crc) handle_frame(r_type, r_buf, r_len);
        rs = S_IDLE;
        return 1;
    }
    }
    rs = S_IDLE;
    return 1;
}

/* ===================== VONG LAP ===================== */
void ros_link_init(void)
{
    active = 0;
    enabled = 0;
    status = ROS_ST_NOT_HOMED;
    rs = S_IDLE;
    home_req = homing = home_abort = 0;
}

uint8_t ros_link_active(void)
{
    return active;
}

int ros_link_poll_blocking(void)
{
    uint8_t b;
    link_task();                                        /* day goi STATE ra USB trong luc home */
    while (link_get_ros(&b)) (void)ros_link_feed(b);    /* PING giu last_rx_tick, ESTOP dat home_abort */
    base_link_task();                                   /* xe: watchdog va STATE_BASE van chay trong luc home */
    uint32_t now = HAL_GetTick();
    if (now - last_home_state_tick >= 100u) {
        last_home_state_tick = now;
        send_state(0);
    }
    return home_abort;
}

/* Home ca tay theo yeu cau cua Pi. Chay chan (khoang 30 s), trong luc do home.c goi ham huy
 * cua cmd_uart.c -> ros_link_poll_blocking() de van nhan goi tu Pi va gui STATE. */
static void run_home(void)
{
    home_req   = 0;
    homing     = 1;
    home_abort = 0;
    base_link_stop();                     /* khong cho xe chay trong luc home tay (khoang 30 s) */
    status &= (uint16_t)~(ROS_ST_ESTOP | ROS_ST_WATCHDOG | ROS_ST_LIMIT);
    last_home_state_tick = HAL_GetTick();
    send_state(0);

    (void)cmd_home_all();                 /* home.c cap nhat home_is_homed() cho tung khop */

    homing = 0;
    uint32_t now = HAL_GetTick();
    last_rx_tick = last_cmd_tick = last_cycle_tick = now;   /* khong thoat che do ROS vi home lau */
    have_new_cmd = 0;
    note_can_cycle(read_all_positions());
    update_homed_flag();
    send_state(0);
}

void ros_link_task(void)
{
    if (!active) return;
    home_sensor_update();                 /* giu bo loc cam bien chay khi o che do ROS */
    uint32_t now = HAL_GetTick();

    /* Pi im lang qua lau: tro lai console */
    if (now - last_rx_tick > ROS_MODE_TIMEOUT_MS) {
        if (enabled) stop_motion();
        base_link_stop();                 /* dung ca 4 banh */
        active = 0;
        arm_used = 0;
        printf("\r\n[Thoat che do ROS: %lu ms khong nhan goi]\r\n> ", (unsigned long)ROS_MODE_TIMEOUT_MS);
        return;
    }

    /* Xe 4 banh: watchdog va STATE_BASE 50 Hz. Chay truoc phan tay may */
    base_link_task();

    /* Chua dung tay may: khong doc CAN (doc 4 khop chua cap nguon mat 4 x 50 ms moi chu ky) */
    if (!arm_used) return;

    /* Watchdog: dang chay ma khong con lenh. Trong luc driver tu chay buoc lon (move_active) KHONG ap dung:
     * dich da biet truoc, Pi khung vai tram ms khong duoc lam tay dung giua chung. Buoc lon tu bao ve bang
     * han T + 0.8 s va bao ve ket truc. Toi noi roi ma Pi van im thi watchdog dung tay ngay. */
    if (enabled && !move_active && now - last_cmd_tick > ROS_WATCHDOG_MS) {
        stop_motion();
        status |= ROS_ST_WATCHDOG;
    }

    /* Pi yeu cau home */
    if (home_req) {
        run_home();
        return;
    }

    uint32_t dt = now - last_cycle_tick;
    if (dt < ROS_CYCLE_MS) return;
    last_cycle_tick = now;

    uint8_t cyc_err = 0;

    /* 0. Buoc lon driver tu chay */
    if (move_req) {
        move_req = 0;
        if (!enabled || homing || (status & ROS_ST_NOT_HOMED)) {
            status |= ROS_ST_MOVE_REJECT;
        } else {
            joint_status_t s = joint_move_timed2(move_req_x10, move_T_ms, move_ta_ms, move_td_ms);
            if (s == JOINT_OK) {
                for (int i = 0; i < JOINT_COUNT; i++) move_target[i] = move_req_x10[i];
                move_active   = 1;
                move_hold     = 0;
                move_deadline = now + move_T_ms + ROS_MOVE_SLACK_MS;
                move_start    = now;
                move_T        = move_T_ms;
                for (int i = 0; i < JOINT_COUNT; i++) move_prev_pos[i] = pos_x10[i];
                status &= (uint16_t)~ROS_ST_MOVE_REJECT;
                status |= ROS_ST_MOVING;
            } else if (s == JOINT_ERR_DRIVER) {
                stop_motion();                    /* joint_move_timed da huy cac lenh dang cho */
                status |= ROS_ST_MOVE_REJECT;
                cyc_err = 1;
            } else {
                status |= ROS_ST_MOVE_REJECT;     /* vuot goc / toc do / gia toc: khong chay gi */
            }
        }
    }

    /* Sau khi toi: lenh Pi da trung dich thi quay lai bam CMD_JOINT */
    if (move_hold && have_new_cmd) {
        uint8_t match = 1;
        for (int i = 0; i < JOINT_COUNT; i++) {
            int32_t e = cmd_x10[i] - move_target[i];
            if (e > ROS_MOVE_RESUME_X10 || e < -ROS_MOVE_RESUME_X10) match = 0;
        }
        if (match) move_hold = 0;
    }

    /* 1. Gui diem dich moi xuong driver (khong gui khi driver dang tu chay hoac cho bat lai) */
    if (enabled && have_new_cmd) {
        have_new_cmd = 0;
        for (uint8_t n = 1; n <= JOINT_COUNT && !move_active && !move_hold; n++) {
            joint_status_t s = joint_stream(n, cmd_x10[n - 1], dt);
            if (s == JOINT_ERR_LIMIT) {
                status |= ROS_ST_LIMIT;           /* lenh bi bo, Pi se thay tay khong toi dich */
            } else if (s == JOINT_ERR_DRIVER) {
                cyc_err = 1;                      /* dich chua cap nhat: chu ky sau gui lai */
            }
        }
#if USE_SERVO
        if (cmd_servo_us != 0 && cmd_servo_us != servo_get_us()) servo_set_us(cmd_servo_us);
#endif
    }

    /* 2. Doc vi tri thuc va co ket truc (1 khop moi chu ky de tiet kiem thoi gian bus) */
    if (read_all_positions()) cyc_err = 1;
    note_can_cycle(cyc_err);

    /* Buoc lon: da toi chua, qua han chua */
    if (move_active) {
        /* Toi noi = DUNG HAN: lech dich <= 0.5 do, da qua thoi gian T, va 2 lan doc lien tiep gan nhu khong doi.
         * 12/12/2026: truoc chi xet lech <= 0.5 do -> bao toi khi tay con dang giam toc 0.5 do cuoi, Pi gui ngay
         * buoc sau, driver doi dich giua luc dang hanh -> giat o moi cho chuyen cong doan (console khong bi
         * vi go lenh sau cach vai giay). */
        uint8_t arrived = ((now - move_start) >= move_T) ? 1u : 0u;
        for (int i = 0; i < JOINT_COUNT; i++) {
            int32_t e = pos_x10[i] - move_target[i];
            int32_t m = pos_x10[i] - move_prev_pos[i];
            if (e > ROS_MOVE_ARRIVE_X10 || e < -ROS_MOVE_ARRIVE_X10) arrived = 0;
            if (m > ROS_MOVE_STILL_X10 || m < -ROS_MOVE_STILL_X10) arrived = 0;
            move_prev_pos[i] = pos_x10[i];
        }
        if (arrived) {
            move_active = 0;
            move_hold   = 1;
            status &= (uint16_t)~ROS_ST_MOVING;
        } else if ((int32_t)(now - move_deadline) > 0) {
            stop_motion();
            status |= ROS_ST_LIMIT;               /* loi: bridge tat gui lenh, Pi bao that bai */
        }
    }
    {
        uint8_t n = (uint8_t)(flag_rr + 1u), f;
        joint_t *j = joint_get(n);
        if (j && zdt_read_flags(j->addr, &f) == ZDT_OK) {
            uint16_t bit = (uint16_t)(ROS_ST_STALL_J1 << flag_rr);
            if (f & (ZDT_FLAG_STALL | ZDT_FLAG_STALL_PROT)) {
                status |= bit;
                if (enabled) stop_motion();
            } else {
                status &= (uint16_t)~bit;
            }
        }
        flag_rr = (uint8_t)((flag_rr + 1u) % JOINT_COUNT);
    }
    (void)zdt_poll_reached();             /* bo cac thong bao "da toi noi" con trong FIFO */

    update_homed_flag();

    /* 3. Gui STATE, kem thoi gian vong lap de Pi biet co kip 50 Hz khong */
    uint32_t used = HAL_GetTick() - now;
    send_state((uint8_t)(used > 255u ? 255u : used));
}
