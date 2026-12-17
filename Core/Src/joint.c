#include "joint.h"
#include <math.h>
#include <stddef.h>

/* ===================== BANG THONG SO KHOP =====================
 * Chinh o day khi thay doi co khi.
 * Toc do / gia toc tinh tai DAU RA khop. Khop 2 tai nang nen de cham va gia toc nho.
 * Quy doi sang dong co: RPM = (do/giay) * ti_so / 6   (vi 1 RPM = 6 do/giay)
 *
 * Goc 0 cua moi khop = giua cam bien hanh trinh (home.c). Khop 2, 3: S_PosTDP = Disable tren driver.
 *
 *  Khop | Ti so | Gioi han (do) | Toc do khop | Gia toc khop | -> Dong co
 *   1   |  12   |  -90 .. +90   |  80 do/s    |  60 do/s2    | 160 RPM
 *   2   |  27   |  -90 .. +90   |  35 do/s    |  40 do/s2    | 158 RPM
 *   3   |  14   |  -90 .. +90   |  43 do/s    |  48 do/s2    | 100 RPM
 *   4   |  1    |  -90 .. +90   |  80 do/s    | 200 do/s2    |  13 RPM
 *
 * 12/12/2026: J2 8 -> 35 do/s (10 -> 40 do/s2), J3 25 -> 43 do/s (35 -> 48 do/s2).
 *   Thu console (lenh all, tu the PRE that): J2 40 do/s 45 do/s2, J3 50 do/s 57 do/s2 van em, khong rung,
 *   khong keu, dong co J2 khong nong. Lay khoang 85 % muc da thu, chua bien cho luc cam hop, pin yeu.
 *   Tinh tai J2 (tay duoi ngang) 3.65 N.m, dong co + hop 1:27 cho khoang 9.6 N.m.
 *   Pi (arm_fast_proxy.py) phai dung CUNG bang nay (tham so vmax_dps, amax_dps2).
 */
static joint_t joints[JOINT_COUNT] = {
    /* addr ratio dir   min    max   dps_x10 acc_x10 offset target */
		{  1,   12,   +1,  -900,   900,   800,    400,    0,     0 },
		{  2,   27,  +1,   -900,   900,   350,    300,    0,     0 },
		{  3,   14,  +1,   -900,   900,   430,    350,    0,     0 },
	    {  4,   1,   +1,   -900,   900,   800,    100,    0,     0 },   /* 17/12: 8 do/s2 */    /* 10 do/s2 (12/12): het rung doan ha, nhac */
};

static zdt_status_t last_err = ZDT_OK;

/* ------------------------------------------------------------------ */

static int32_t joint_to_motor(const joint_t *j, int32_t deg_x10)
{
    return j->offset_x10 + (int32_t)j->dir * (int32_t)j->ratio * deg_x10;
}

/* chia lam tron ve so nguyen gan nhat (ca so am) */
static int32_t div_round(int32_t a, int32_t b)
{
    return (a >= 0) ? (a + b / 2) / b : -((-a + b / 2) / b);
}

static int32_t motor_to_joint(const joint_t *j, int32_t motor_x10)
{
    return div_round((motor_x10 - j->offset_x10) * j->dir, (int32_t)j->ratio);
}

/* do/s (x10) cua khop -> RPM (x10) cua dong co */
static uint16_t dps_to_rpm_x10(const joint_t *j, float dps)
{
    float rpm_x10 = dps * (float)j->ratio / 6.0f * 10.0f;
    if (rpm_x10 < 1.0f)     rpm_x10 = 1.0f;
    if (rpm_x10 > 30000.0f) rpm_x10 = 30000.0f;
    return (uint16_t)(rpm_x10 + 0.5f);
}

/* do/s^2 cua khop -> RPM/s cua dong co */
static uint16_t acc_to_rpm_s(const joint_t *j, float dps2)
{
    float a = dps2 * (float)j->ratio / 6.0f;
    if (a < 1.0f)     a = 1.0f;
    if (a > 65535.0f) a = 65535.0f;
    return (uint16_t)(a + 0.5f);
}

static joint_status_t drv(zdt_status_t s)
{
    last_err = s;
    return (s == ZDT_OK) ? JOINT_OK : JOINT_ERR_DRIVER;
}

/* ------------------------------------------------------------------ */

void joint_init(void)
{
    for (int i = 0; i < JOINT_COUNT; i++) joints[i].target_x10 = 0;
}

joint_t *joint_get(uint8_t n)
{
    if (n < 1 || n > JOINT_COUNT) return NULL;
    return &joints[n - 1];
}

const char *joint_status_str(joint_status_t s)
{
    switch (s) {
    case JOINT_OK:         return "OK";
    case JOINT_ERR_ARG:    return "so khop sai (1..4)";
    case JOINT_ERR_LIMIT:  return "ngoai gioi han goc";
    case JOINT_ERR_DRIVER: return zdt_status_str(last_err);
    default:               return "loi khac";
    }
}

zdt_status_t joint_last_driver_error(void) { return last_err; }

joint_status_t joint_move(uint8_t n, int32_t deg_x10)
{
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    if (deg_x10 < j->min_x10 || deg_x10 > j->max_x10) return JOINT_ERR_LIMIT;

    zdt_status_t s = zdt_move(j->addr, joint_to_motor(j, deg_x10),
                              dps_to_rpm_x10(j, j->dps_x10 / 10.0f),
                              acc_to_rpm_s(j, j->acc_x10 / 10.0f),
                              acc_to_rpm_s(j, j->acc_x10 / 10.0f),
                              ZDT_MOVE_ABSOLUTE);
    if (s == ZDT_OK) j->target_x10 = deg_x10;
    return drv(s);
}

joint_status_t joint_move_rel(uint8_t n, int32_t delta_x10)
{
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    return joint_move(n, j->target_x10 + delta_x10);
}

/* Dong bo thoi gian: moi khop i di quang duong d_i voi toc do v_i, gia toc a_i.
 *   t_a = max(v_i / a_i)        thoi gian tang toc chung (lay khop tang toc lau nhat)
 *   T   = max(d_i / v_i) + t_a  tong thoi gian chung (lay khop cham nhat)
 *   v_i' = d_i / (T - t_a)      toc do moi, luon <= v_i
 *   a_i' = v_i' / t_a           gia toc moi, luon <= a_i
 * => tat ca khop bat dau, tang toc, giam toc va toi noi cung luc, khong khop nao vuot gioi han toc do. */
joint_status_t joint_move_all(const int32_t deg_x10[JOINT_COUNT])
{
    float d[JOINT_COUNT], t_a = 0.0f, t_move = 0.0f;

    for (int i = 0; i < JOINT_COUNT; i++) {
        joint_t *j = &joints[i];
        if (deg_x10[i] < j->min_x10 || deg_x10[i] > j->max_x10) return JOINT_ERR_LIMIT;
        int32_t diff = deg_x10[i] - j->target_x10;
        d[i] = (float)((diff < 0) ? -diff : diff) / 10.0f;
        if (d[i] <= 0.0f) continue;
        float v = j->dps_x10 / 10.0f, a = j->acc_x10 / 10.0f;
        if (v / a > t_a)     t_a = v / a;
        if (d[i] / v > t_move) t_move = d[i] / v;
    }
    if (t_move <= 0.0f) return JOINT_OK;          /* khong khop nao can di chuyen */

    for (int i = 0; i < JOINT_COUNT; i++) {
        if (d[i] <= 0.0f) continue;
        joint_t *j = &joints[i];
        float v = d[i] / t_move;                   /* = d_i / (T - t_a) */
        float a = v / t_a;
        zdt_status_t s = zdt_move_ex(j->addr, joint_to_motor(j, deg_x10[i]),
                                     dps_to_rpm_x10(j, v), acc_to_rpm_s(j, a), acc_to_rpm_s(j, a),
                                     ZDT_MOVE_ABSOLUTE, 1);
        if (s != ZDT_OK) {
            joint_stop_all();                      /* huy cac lenh da cho de khong chay nham sau nay */
            return drv(s);
        }
    }
    zdt_status_t s = zdt_sync_trigger();
    if (s == ZDT_OK) {
        for (int i = 0; i < JOINT_COUNT; i++) joints[i].target_x10 = deg_x10[i];
    }
    return drv(s);
}

/* ===================== CHAY THEO THOI GIAN CHO TRUOC (CMD_MOVE tu Pi, 12/12/2026) =====================
 * Driver TU CHAY mot buoc lon: Pi gui goc dich + T + ta mot lan, khong gui tung diem nua.
 * Hinh thang chung cho ca 4 khop: tang toc ta, chay deu T - 2 ta, giam toc ta.
 *   v_i = d_i / (T - ta)     a_i = v_i / ta
 * Moi khop co v, a TI LE voi quang duong d_i, nen ca 4 khop cung bat dau, cung toi noi, va duong di
 * trong khong gian khop la duong THANG (dau kep di dung duong Pi da tinh truoc).
 * Pi tinh T, ta theo CUNG bang toc do o tren. Lam tron giua Pi va STM32 nen cho phep vuot 5 %. */
#ifndef JOINT_TIMED_MARGIN
#define JOINT_TIMED_MARGIN 1.05f
#endif

/* Lam tron LEN (toc do 0.1 RPM, gia toc 1 RPM/s): khop toi noi som mot chut roi giu, khong bao gio tre */
static uint16_t rpm_x10_up(const joint_t *j, float dps)
{
    float r = dps * (float)j->ratio / 6.0f * 10.0f;
    if (r > 30000.0f) r = 30000.0f;
    uint16_t u = (uint16_t)(r + 0.999f);
    return u < 1u ? 1u : u;
}

static uint16_t acc_rpm_s_up(const joint_t *j, float dps2)
{
    float r = dps2 * (float)j->ratio / 6.0f;
    if (r > 65535.0f) r = 65535.0f;
    uint16_t u = (uint16_t)(r + 0.999f);
    return u < 1u ? 1u : u;
}

/* Toc do de khop toi dich DUNG thoi diem T voi gia toc da lam tron (12/12/2026).
 * Driver nhan gia toc theo buoc 1 RPM/s. Khop 4 truyen 1:1 nen moi buoc = 6 do/s2 o dau ra (khop 2 chi 0.22).
 * Truoc day lam tron ca gia toc va toc do LEN mot cach doc lap: khop 4 chay truoc khop 2, 3, kep nghieng tam thoi
 * toi 4 do (GRASP -> CARRY_F). Nay giu gia toc lam tron, tinh lai toc do tu d = v (T - v / a):
 *   v = (a T - sqrt(a^2 T^2 - 4 a d)) / 2   (lam tron len 0.1 RPM, khong bao gio tre). Mo phong: nghieng con 1.3-1.9 do. */
static uint16_t rpm_x10_for_time(const joint_t *j, float d, float T, uint16_t acc_rpm_s)
{
    float ar = (float)acc_rpm_s * 6.0f / (float)j->ratio;
    float disc = ar * ar * T * T - 4.0f * ar * d;
    if (disc < 0.0f) disc = 0.0f;
    return rpm_x10_up(j, (ar * T - sqrtf(disc)) / 2.0f);
}

joint_status_t joint_move_timed(const int32_t deg_x10[JOINT_COUNT], uint32_t T_ms, uint32_t ta_ms)
{
    if (T_ms < 100u || T_ms > 60000u || ta_ms < 20u || 2u * ta_ms > T_ms) return JOINT_ERR_ARG;
    const float T = (float)T_ms / 1000.0f, ta = (float)ta_ms / 1000.0f;
    float v[JOINT_COUNT], a[JOINT_COUNT], dist[JOINT_COUNT];

    /* Kiem tra het truoc, chua gui gi: mot khop vuot thi khong khop nao chay */
    for (int i = 0; i < JOINT_COUNT; i++) {
        joint_t *j = &joints[i];
        if (deg_x10[i] < j->min_x10 || deg_x10[i] > j->max_x10) return JOINT_ERR_LIMIT;
        int32_t diff = deg_x10[i] - j->target_x10;
        float d = (float)((diff < 0) ? -diff : diff) / 10.0f;
        dist[i] = d;
        v[i] = d / (T - ta);
        a[i] = v[i] / ta;
        if (v[i] > (float)j->dps_x10 / 10.0f * JOINT_TIMED_MARGIN) return JOINT_ERR_LIMIT;
        if (a[i] > (float)j->acc_x10 / 10.0f * JOINT_TIMED_MARGIN) return JOINT_ERR_LIMIT;
    }

    uint8_t any = 0;
    for (int i = 0; i < JOINT_COUNT; i++) {
        joint_t *j = &joints[i];
        if (deg_x10[i] == j->target_x10) continue;
        uint16_t acc = acc_rpm_s_up(j, a[i]);
        zdt_status_t s = zdt_move_ex(j->addr, joint_to_motor(j, deg_x10[i]),
                                     rpm_x10_for_time(j, dist[i], T, acc), acc, acc, ZDT_MOVE_ABSOLUTE, 1);
        if (s != ZDT_OK) {
            joint_stop_all();                      /* huy cac lenh da cho dong bo */
            return drv(s);
        }
        any = 1;
    }
    if (!any) return JOINT_OK;
    zdt_status_t s = zdt_sync_trigger();          /* ca 4 khop bat dau cung luc */
    if (s == ZDT_OK) {
        for (int i = 0; i < JOINT_COUNT; i++) joints[i].target_x10 = deg_x10[i];
    }
    return drv(s);
}

/* Thoi gian ngan nhat cho buoc tu dich hien tai toi deg_x10[] theo bang toc do. Dung CUNG cong thuc voi
 * Pi (arm_fast_proxy.py) de lenh console mv giong het luc chay ROS.
 * Voi ti le tang toc f = ta / T:  v_i = d_i / (T (1 - f)) <= vmax_i,  a_i = d_i / (f (1 - f) T^2) <= amax_i
 *   => T >= d_i / (vmax_i (1 - f))  va  T >= sqrt(d_i / (f (1 - f) amax_i)).  Thu f = 0.10 .. 0.50, lay T nho nhat.
 * Lam tron T, ta LEN boi 10 ms. Tra ve 0 neu khong khop nao can chay. */
uint32_t joint_plan_time(const int32_t deg_x10[JOINT_COUNT], uint32_t *ta_ms)
{
    float best_T = 1e9f, best_f = 0.3f;
    uint8_t any = 0;
    for (int k = 10; k <= 50; k++) {
        float f = (float)k / 100.0f, T = 0.0f;
        for (int i = 0; i < JOINT_COUNT; i++) {
            joint_t *j = &joints[i];
            int32_t diff = deg_x10[i] - j->target_x10;
            float d = (float)((diff < 0) ? -diff : diff) / 10.0f;
            if (d <= 0.0f) continue;
            any = 1;
            float tv = d / ((float)j->dps_x10 / 10.0f * (1.0f - f));
            float q  = d / (f * (1.0f - f) * ((float)j->acc_x10 / 10.0f));
            float r = q > 0.0f ? q : 0.0f, ta;            /* sqrt bang Newton, khong can libm */
            ta = r > 1.0f ? r : 1.0f;
            for (int it = 0; it < 30; it++) ta = 0.5f * (ta + r / ta);
            if (tv > T) T = tv;
            if (ta > T) T = ta;
        }
        if (T < best_T) { best_T = T; best_f = f; }
    }
    if (!any) return 0;
    if (best_T < 0.3f) best_T = 0.3f;
    uint32_t T_ms = ((uint32_t)(best_T * 1000.0f) + 9u) / 10u * 10u;
    uint32_t ta   = ((uint32_t)(best_f * (float)T_ms) + 9u) / 10u * 10u;
    if (ta < 20u) ta = 20u;
    if (2u * ta > T_ms) ta = T_ms / 2u;
    if (ta_ms) *ta_ms = ta;
    return T_ms;
}

/* He so gia toc khi streaming: gia toc lenh cho driver = acc_x10 cua khop x he so nay.
 * Moi chu ky driver nhan dich moi, gia toc qua nho thi khop khong kip bam theo. */
#ifndef JOINT_STREAM_ACC_GAIN
#define JOINT_STREAM_ACC_GAIN 4.0f
#endif

joint_status_t joint_stream(uint8_t n, int32_t deg_x10, uint32_t dt_ms)
{
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    if (deg_x10 < j->min_x10 || deg_x10 > j->max_x10) return JOINT_ERR_LIMIT;

    int32_t diff = deg_x10 - j->target_x10;
    if (diff == 0) return JOINT_OK;              /* dich khong doi, khong ton bus CAN */
    if (dt_ms < 5u) dt_ms = 5u;

    float dist = (float)((diff < 0) ? -diff : diff) / 10.0f;   /* do */
    float vmax = j->dps_x10 / 10.0f;
    float v    = dist / ((float)dt_ms / 1000.0f) * 1.3f;
    if (v > vmax) v = vmax;
    if (v < 0.5f) v = 0.5f;
    float a = (j->acc_x10 / 10.0f) * JOINT_STREAM_ACC_GAIN;

    /* LAM TRON LEN (khong lam tron gan nhat): don vi toc do cua ZDT la 0.1 RPM truc dong co.
     * Khop ti so nho (khop 4 = 1:1) thi 0.1 RPM = 0.6 do/s tai khop, lam tron xuong se lam
     * khop cham hon lenh va tre dan so voi cac khop khac. Lam tron len thi khop toi diem dich
     * cua chu ky som hon mot chut roi dung cho, khong bao gio tre. */
    float rpm_x10 = v * (float)j->ratio / 6.0f * 10.0f;
    float acc_rpm = a * (float)j->ratio / 6.0f;
    uint16_t rpm_cmd = (uint16_t)(rpm_x10 > 30000.0f ? 30000.0f : rpm_x10 + 0.999f);
    uint16_t acc_cmd = (uint16_t)(acc_rpm > 65535.0f ? 65535.0f : acc_rpm + 0.999f);
    if (rpm_cmd < 1) rpm_cmd = 1;
    if (acc_cmd < 1) acc_cmd = 1;

    zdt_status_t s = zdt_move(j->addr, joint_to_motor(j, deg_x10),
                              rpm_cmd, acc_cmd, acc_cmd, ZDT_MOVE_ABSOLUTE);
    if (s == ZDT_OK) j->target_x10 = deg_x10;
    return drv(s);
}

joint_status_t joint_set_target(uint8_t n, int32_t deg_x10)
{
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    j->target_x10 = deg_x10;
    return JOINT_OK;
}

joint_status_t joint_read(uint8_t n, int32_t *deg_x10)
{
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    int32_t m;
    zdt_status_t s = zdt_read_position(j->addr, &m);
    if (s == ZDT_OK) *deg_x10 = motor_to_joint(j, m);
    return drv(s);
}

joint_status_t joint_set_speed(uint8_t n, uint16_t dps_x10, uint16_t acc_x10)
{
    joint_t *j = joint_get(n);
    if (!j || dps_x10 == 0) return JOINT_ERR_ARG;
    j->dps_x10 = dps_x10;
    if (acc_x10 != 0) j->acc_x10 = acc_x10;
    return JOINT_OK;
}

joint_status_t joint_zero_here(uint8_t n)
{
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    zdt_status_t s = zdt_zero_position(j->addr);
    if (s == ZDT_OK) { j->offset_x10 = 0; j->target_x10 = 0; }
    return drv(s);
}

joint_status_t joint_enable(uint8_t n, int on)
{
    if (n == 0) {
        joint_status_t r = JOINT_OK;
        for (uint8_t i = 1; i <= JOINT_COUNT; i++) {
            if (joint_enable(i, on) != JOINT_OK) r = JOINT_ERR_DRIVER;
        }
        return r;
    }
    joint_t *j = joint_get(n);
    if (!j) return JOINT_ERR_ARG;
    return drv(zdt_enable(j->addr, on));
}

void joint_stop_all(void)
{
    for (int i = 0; i < JOINT_COUNT; i++) (void)zdt_stop(joints[i].addr);
}

joint_status_t joint_home(uint8_t n)
{
    (void)n;
    /* TODO khi co cong tac hanh trinh:
     *  1. chay cham ve phia cong tac (che do toc do hoac lenh ve 0 cua driver)
     *  2. khi cong tac tac dong: dung, zdt_zero_position(), dat offset neu cong tac khong nam o 0 do
     *  3. lui ra mot doan nho */
    return JOINT_ERR_ARG;
}
