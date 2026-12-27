#include "cmd_uart.h"
#include "uart_rx.h"
#include "link.h"
#include "ros_link.h"
#include "zdt_x42s.h"
#include "bsp_can.h"
#include "joint.h"
#include "home.h"
#include "wrist.h"
#include "motor.h"
#include "mecanum.h"
#include "main.h"

/* 0 = khong dung gripper, 1 = co gripper servo tren PA6 (TIM3 CH1) */
#ifndef USE_SERVO
#define USE_SERVO 1
#endif

#if USE_SERVO
#include "servo.h"
/* 3 diem hanh trinh gripper voi cach lap tay don hien tai (s cang nho cang mo).
 * Tu so do: s 500 = 53 mm, s 1000 = 23 mm, s 1300 = dong chat. Khoang 0,06 mm/us. */
#define GRIP_OPEN_US    500    /* mo toi da = gioi han servo, ~53 mm */
#define GRIP_HOLD_US    850    /* kep vat 35 mm: ra lenh ~32 mm de co luc kep */
#define GRIP_CLOSE_US  1270    /* dong het: 2 ngon vua cham nhau, khong ep them */
#define GRIP_STEP_US   10      /* moi 20 ms tien 10 us = 500 us/giay */
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern UART_HandleTypeDef huart1;   /* do CubeMX tao trong main.c */

#define LINE_MAX 96
#define ARG_MAX  12
static char    line[LINE_MAX];
static uint8_t line_len = 0;

/* ------------------------------------------------------------------ */
/* Tien ich in / doc so co 1 chu so thap phan, khong can printf %f */

static void print_x10(int32_t v)
{
    if (v < 0) { putchar('-'); v = -v; }
    printf("%ld.%ld", (long)(v / 10), (long)(v % 10));
}

static int32_t parse_x10(const char *s)
{
    float f = strtof(s, NULL);
    return (int32_t)(f * 10.0f + ((f < 0) ? -0.5f : 0.5f));
}

static uint16_t u16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static uint32_t u32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static int32_t sgn32(uint8_t sign, const uint8_t *p) { int32_t v = (int32_t)u32(p); return sign ? -v : v; }

static void report(const char *what, zdt_status_t s)
{
    printf("%s: %s\r\n", what, zdt_status_str(s));
}

static void jreport(const char *what, uint8_t n, joint_status_t s)
{
    printf("%s khop %u: %s\r\n", what, n, joint_status_str(s));
}

/* Doc so khop tu chuoi, tra ve 1..4 hoac 0 neu sai (co in loi) */
static uint8_t arg_joint(const char *s)
{
    if (s == NULL) { printf("Thieu so khop (1..%d)\r\n", JOINT_COUNT); return 0; }
    int n = atoi(s);
    if (n < 1 || n > JOINT_COUNT) { printf("So khop sai: %s (1..%d)\r\n", s, JOINT_COUNT); return 0; }
    return (uint8_t)n;
}

/* ------------------------------------------------------------------ */
/* Doc trang thai / cau hinh cua 1 driver (dung cho do loi) */

static void show_status(uint8_t addr)
{
    uint8_t b[36];
    zdt_status_t s = zdt_read_long(addr, 0x43, 0x7A, b, 36);
    if (s != ZDT_OK) { printf("Doc trang thai driver %u: %s\r\n", addr, zdt_status_str(s)); return; }
    printf("--- Driver %u ---\r\n", addr);
    printf("Dien ap nguon : %u mV\r\n", u16(&b[3]));
    printf("Dong nguon    : %u mA\r\n", u16(&b[5]));
    printf("Dong pha      : %u mA\r\n", u16(&b[7]));
    printf("Vi tri dich   : "); print_x10(sgn32(b[13], &b[14])); printf(" do (truc dong co)\r\n");
    printf("Toc do thuc   : "); print_x10(b[18] ? -(int32_t)u16(&b[19]) : (int32_t)u16(&b[19])); printf(" RPM\r\n");
    printf("Vi tri thuc   : "); print_x10(sgn32(b[21], &b[22])); printf(" do (truc dong co)\r\n");
    { int32_t e = sgn32(b[26], &b[27]);
      printf("Sai so vi tri : %s%ld.%02ld do\r\n", e < 0 ? "-" : "", (long)((e < 0 ? -e : e) / 100), (long)((e < 0 ? -e : e) % 100)); }
    printf("Nhiet do      : %s%u C\r\n", b[31] ? "-" : "", b[32]);
    printf("Co he thong 0x%02X, co dong co 0x%02X\r\n", b[33], b[34]);
}

static void show_config(uint8_t addr)
{
    static const char *pul[] = { "PUL_OFF", "PUL_ENA", "ESI_RCO", "pLR_ESI" };
    static const char *ser[] = { "OFF", "ESI_ALO", "UART", "CAN", "uLR_ESI" };
    static const char *en[]  = { "L", "H", "Hold" };
    static const char *rsp[] = { "None", "Receive", "Reached", "Both", "Other" };
    uint8_t b[36];
    zdt_status_t s = zdt_read_long(addr, 0x42, 0x6C, b, 36);
    if (s != ZDT_OK) { printf("Doc cau hinh driver %u: %s\r\n", addr, zdt_status_str(s)); return; }
    printf("--- Driver %u ---\r\n", addr);
    printf("Che do        : %s\r\n", b[4] ? "FOC vong kin" : "VONG HO");
    printf("P_Pul         : %s\r\n", b[5] < 4 ? pul[b[5]] : "?");
    printf("P_Serial      : %s\r\n", b[6] < 5 ? ser[b[6]] : "?");
    printf("En            : %s\r\n", b[7] < 3 ? en[b[7]] : "?");
    printf("Ma_Limit      : %u mA\r\n", u16(&b[15]));
    printf("Vm_Limit      : %u RPM\r\n", u16(&b[17]));
    printf("Response      : %s\r\n", b[24] < 5 ? rsp[b[24]] : "?");
    printf("Bao ve ket    : %u (toc do %u RPM, dong %u mA, %u ms)\r\n", b[26], u16(&b[27]), u16(&b[29]), u16(&b[31]));
    printf("Cua so toi noi: %u (x0.1 do)\r\n", u16(&b[33]));
}

/* ------------------------------------------------------------------ */
/* BANG THONG SO DA DO cho tung khop. STM32 tu ghi TAM vao driver moi lan khoi dong
 * (va khi go lenh "tune"). Khong luu vao flash driver, tat 24 V la driver ve mac dinh.
 * stiff = 0: khong ghi do cung.  vel_kp = 0: khong ghi PID. Kp vi tri giu mac dinh 126640.
 * Khop 1..3 co hop so nen de mac dinh driver. */
typedef struct {
    uint8_t  joint;
    uint32_t stiff;      /* he so cung */
    uint32_t vel_kp;     /* Kp vong toc do */
    uint32_t vel_ki;     /* Ki vong toc do */
} joint_tune_t;

static const joint_tune_t tune_table[] = {
    /* khop  do cung  Kp toc do  Ki toc do
     * 12/12/2026: Ki 60 -> 300 (het troi cham ~1 s ve dich), Kp 25000 -> 60000 (bot rung doan ha, nhac).
     * Treo 200 g: lech 0.5-1 do. Cung voi gia toc J4 10 do/s2 trong joint.c thi het rung. */
    {  4,    3000,    60000,    200 },
};

static void apply_tuning(void)
{
    for (unsigned i = 0; i < sizeof(tune_table) / sizeof(tune_table[0]); i++) {
        const joint_tune_t *t = &tune_table[i];
        joint_t *j = joint_get(t->joint);
        if (!j) continue;
        printf("Ghi thong so khop %u:", t->joint);
        if (t->stiff) {
            zdt_status_t s = zdt_write_stiffness(j->addr, t->stiff, 0);
            printf(" do cung %lu %s,", (unsigned long)t->stiff, s == ZDT_OK ? "OK" : zdt_status_str(s));
            HAL_Delay(20);
        }
        if (t->vel_kp) {
            zdt_pid_t p = { ZDT_PID_DEFAULT_POS_KP, ZDT_PID_DEFAULT_POS_KP, t->vel_kp, t->vel_ki };
            zdt_status_t s = zdt_write_pid(j->addr, &p, 0);
            printf(" PID toc do %lu/%lu %s", (unsigned long)t->vel_kp, (unsigned long)t->vel_ki,
                   s == ZDT_OK ? "OK" : zdt_status_str(s));
            HAL_Delay(20);
        }
        printf("\r\n");
    }
}

/* ------------------------------------------------------------------ */
/* Chinh vong dieu khien driver (firmware X). Mac dinh KHONG luu: tat nguon driver la ve gia tri cu.
 * Them chu "luu" o cuoi lenh de luu vinh vien. */

static int is_store_word(const char *s) { return s && !strcmp(s, "luu"); }

static void show_pid(uint8_t n)
{
    zdt_pid_t p;
    zdt_status_t s = zdt_read_pid(joint_get(n)->addr, &p);
    if (s != ZDT_OK) { report("Doc PID", s); return; }
    printf("Khop %u PID: Kp vi tri (hinh thang) %lu, Kp vi tri (truc tiep) %lu, Kp toc do %lu, Ki toc do %lu\r\n",
           n, (unsigned long)p.pos_kp_trap, (unsigned long)p.pos_kp_direct,
           (unsigned long)p.vel_kp, (unsigned long)p.vel_ki);
}

/* Mac dinh he so cung phu thuoc firmware cua driver. Tra ve 0 neu khong doc duoc firmware */
static uint32_t stiff_default(uint8_t n)
{
    uint16_t fw = 0, hw = 0;
    if (zdt_read_version(joint_get(n)->addr, &fw, &hw) != ZDT_OK) return 0;
    return (fw >= 206) ? ZDT_STIFF_DEFAULT_FW206 : ZDT_STIFF_DEFAULT_FW204;
}

static void show_stiffness(uint8_t n)
{
    uint32_t v;
    zdt_status_t s = zdt_read_stiffness(joint_get(n)->addr, &v);
    if (s != ZDT_OK) { report("Doc he so cung", s); return; }
    printf("Khop %u he so cung: %lu (mac dinh theo firmware %lu)\r\n",
           n, (unsigned long)v, (unsigned long)stiff_default(n));
}

/* rig <n>  |  rig <n> <gia tri> [luu]  |  rig <n> md [luu] */
static void cmd_rig(int argc, char **argv)
{
    uint8_t n;
    if (!(n = arg_joint(argc > 1 ? argv[1] : NULL))) return;
    if (argc < 3) { show_stiffness(n); return; }

    uint32_t v;
    if (!strcmp(argv[2], "md")) {
        v = stiff_default(n);
        if (v == 0) { printf("Khong doc duoc firmware driver, khong biet mac dinh\r\n"); return; }
    } else {
        v = (uint32_t)strtoul(argv[2], NULL, 10);
    }
    if (v < 50 || v > 4000) { printf("He so cung phai trong 50..4000\r\n"); return; }
    uint8_t store = is_store_word(argc > 3 ? argv[3] : NULL);

    report(store ? "Ghi va LUU he so cung" : "Ghi tam he so cung", zdt_write_stiffness(joint_get(n)->addr, v, store));
    HAL_Delay(50);
    show_stiffness(n);
}

/* pid <n>
 * pid <n> <KpViTriHT> <KpViTriTT> <KpTocDo> <KiTocDo> [luu]
 * pid <n> v <KpTocDo> [KiTocDo] [luu]   chi doi vong toc do, giu nguyen vong vi tri
 * pid <n> md [luu]                      tra ve mac dinh */
static void cmd_pid(int argc, char **argv)
{
    uint8_t n;
    if (!(n = arg_joint(argc > 1 ? argv[1] : NULL))) return;
    if (argc < 3) { show_pid(n); return; }

    uint8_t   addr  = joint_get(n)->addr;
    uint8_t   store = is_store_word(argv[argc - 1]);
    int       nums  = argc - 2 - (store ? 1 : 0);      /* so tham so so sau <n> */
    zdt_pid_t p;

    if (!strcmp(argv[2], "md")) {
        p.pos_kp_trap = p.pos_kp_direct = ZDT_PID_DEFAULT_POS_KP;
        p.vel_kp = ZDT_PID_DEFAULT_VEL_KP;
        p.vel_ki = ZDT_PID_DEFAULT_VEL_KI;
    }
    else if (!strcmp(argv[2], "v")) {
        if (nums < 2) { printf("Vi du: pid 4 v 23000   hoac   pid 4 v 23000 26\r\n"); return; }
        zdt_status_t s = zdt_read_pid(addr, &p);          /* lay vong vi tri hien tai */
        if (s != ZDT_OK) { report("Doc PID", s); return; }
        p.vel_kp = (uint32_t)strtoul(argv[3], NULL, 10);
        if (nums >= 3) p.vel_ki = (uint32_t)strtoul(argv[4], NULL, 10);
    }
    else {
        if (nums < 4) { printf("Can du 4 so. Vi du: pid 4 126640 126640 15600 26\r\n"); return; }
        p.pos_kp_trap   = (uint32_t)strtoul(argv[2], NULL, 10);
        p.pos_kp_direct = (uint32_t)strtoul(argv[3], NULL, 10);
        p.vel_kp        = (uint32_t)strtoul(argv[4], NULL, 10);
        p.vel_ki        = (uint32_t)strtoul(argv[5], NULL, 10);
    }

    /* chan gia tri vo ly de tranh go nham (vd thieu/thua chu so) */
    if (p.pos_kp_trap < 1000 || p.pos_kp_trap > 500000 ||
        p.pos_kp_direct < 1000 || p.pos_kp_direct > 500000 ||
        p.vel_kp < 1000 || p.vel_kp > 100000 || p.vel_ki > 1000) {
        printf("Gia tri ngoai khoang cho phep: Kp vi tri 1000..500000, Kp toc do 1000..100000, Ki toc do 0..1000\r\n");
        return;
    }
    report(store ? "Ghi va LUU PID" : "Ghi tam PID", zdt_write_pid(addr, &p, store));
    HAL_Delay(50);          /* driver can thoi gian sau lenh ghi, doc ngay thi khong tra loi */
    show_pid(n);
}

/* ------------------------------------------------------------------ */
/* Buoc lon driver tu chay, giong het CMD_MOVE tu Pi (12/12/2026). In:
 *   - thoi gian du kien va thuc te (toi noi = qua T, 4 khop lech <= 0.5 do, da dung han)
 *   - sai so vong kin cua tung driver lon nhat trong luc chay (so tren OLED, do phia dong co, lenh 37)
 *   - khop 4: so lan sai so doi dau (dao dong), sai so luc toi noi
 * Tra ve 1 neu toi noi. Doc them 4 sai so moi 20 ms nen chi dung o console. */
static float mv_tl_giam = 2.0f;   /* 17/12/2026: giam toc dai gap may lan tang toc (lenh tg), giong ty_le_giam cua Pi */

static int run_mv(const int32_t d[JOINT_COUNT])
{
    uint32_t ta = 0, td = 0, T = joint_plan_time2(d, mv_tl_giam, &ta, &td);
    if (!T) { printf("Da o dich\r\n"); return 1; }
    printf("Du kien %lu ms (tang toc %lu ms, giam toc %lu ms)\r\n", (unsigned long)T, (unsigned long)ta,
           (unsigned long)td);
    uint32_t t0 = HAL_GetTick();
    joint_status_t s = joint_move_timed2(d, T, ta, td);
    if (s != JOINT_OK) { printf("Khong chay: %s\r\n", joint_status_str(s)); return 0; }
    int32_t worst = 0, prev[JOINT_COUNT] = { 0 };
    int32_t emax[JOINT_COUNT] = { 0 }, e4_last = 0;
    int doi_dau = 0, sign4 = 0;
    uint8_t ok = 0;
    while (HAL_GetTick() - t0 < T + 3000u) {
        HAL_Delay(20);
        ok = (HAL_GetTick() - t0 >= T) ? 1 : 0;
        worst = 0;
        for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
            int32_t v;
            if (joint_read(n, &v) != JOINT_OK) { ok = 0; continue; }
            int32_t e = v - d[n - 1]; if (e < 0) e = -e;
            int32_t m = v - prev[n - 1]; if (m < 0) m = -m;
            prev[n - 1] = v;
            if (e > worst) worst = e;
            if (e > 5 || m > 1) ok = 0;
            int32_t pe;
            if (zdt_read_pos_err(joint_get(n)->addr, &pe) == ZDT_OK) {
                int32_t a = pe < 0 ? -pe : pe;
                if (a > emax[n - 1]) emax[n - 1] = a;
                if (n == 4) {
                    e4_last = pe;
                    /* dem doi dau khi vuot nguong 0.05 do (bo nhieu quanh 0) */
                    int sg = (pe > 5) ? 1 : (pe < -5) ? -1 : 0;
                    if (sg && sign4 && sg != sign4) doi_dau++;
                    if (sg) sign4 = sg;
                }
            }
        }
        if (ok) break;
    }
    printf("%s sau %lu ms, lech lon nhat ", ok ? "Toi noi" : "CHUA TOI", (unsigned long)(HAL_GetTick() - t0));
    print_x10(worst); printf(" do\r\n");
    printf("Sai so driver lon nhat (do, nhu OLED):");
    for (int i = 0; i < JOINT_COUNT; i++) printf(" J%d %ld.%02ld", i + 1, (long)(emax[i] / 100), (long)(emax[i] % 100));
    printf("\r\nKhop 4: doi dau %d lan, luc toi noi %s%ld.%02ld do\r\n", doi_dau, e4_last < 0 ? "-" : "",
           (long)((e4_last < 0 ? -e4_last : e4_last) / 100), (long)((e4_last < 0 ? -e4_last : e4_last) % 100));
    return ok;
}

static void cmd_scan(void)
{
    printf("Quet bus CAN:\r\n");
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        uint16_t fw = 0, hw = 0;
        zdt_status_t s = zdt_read_version(joint_get(n)->addr, &fw, &hw);
        printf("  Khop %u (dia chi %u): ", n, joint_get(n)->addr);
        if (s == ZDT_OK) printf("firmware %u, phan cung 0x%04X\r\n", fw, hw);
        else             printf("%s\r\n", zdt_status_str(s));
    }
}

/* Ham "huy" truyen cho home.c, duoc goi lien tuc trong luc home va trong lsw w.
 *   Console : bam phim bat ky = huy. Byte lay tu bo dem ngat (uart_rx.c), KHONG doc RDR truc tiep
 *             (ngat da lay byte, doc RDR o day se khong bao gio thay phim bam).
 *   Che do ROS (home do Pi yeu cau): chi huy khi nhan CMD_ESTOP. Goi PING / CMD_JOINT tu Pi van
 *             duoc xu ly binh thuong, khong bi coi la "bam phim". */
static int uart_key_abort(void)
{
    wrist_update();         /* khop 5 tiep tuc chay cham trong luc home */
#if USE_SERVO
    (void)servo_update();   /* cho gripper tiep tuc chay cham trong luc home */
#endif
    if (ros_link_active()) return ros_link_poll_blocking();
    return link_any_key();              /* phim bam tu USB hoac UART */
}

static void print_lsw(void)
{
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        printf("  K%u: %s (chan %s)", n, home_sensor(n) ? "TAC DONG" : "tu do   ", home_pin_level(n) ? "H" : "L");
        printf(n < JOINT_COUNT ? " |" : "\r\n");
    }
}

static void cmd_lsw(int watch)
{
    print_lsw();
    if (!watch) return;
    printf("Dang theo doi, dua kim loai lai gan tung cam bien. Bam phim bat ky de thoat.\r\n");
    uint8_t last[JOINT_COUNT];
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) last[n - 1] = home_sensor(n);
    while (!uart_key_abort()) {
        home_sensor_update();
        uint8_t changed = 0;
        for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
            uint8_t s = home_sensor(n);
            if (s != last[n - 1]) { last[n - 1] = s; changed = 1; }
        }
        if (changed) print_lsw();
    }
    printf("Thoat theo doi\r\n");
}

static void cmd_positions(void)
{
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        int32_t deg;
        joint_status_t s = joint_read(n, &deg);
        printf("  Khop %u: ", n);
        if (s == JOINT_OK) { print_x10(deg); printf(" do"); }
        else               printf("%s", joint_status_str(s));
        printf("   (dich "); print_x10(joint_get(n)->target_x10);
        printf(")%s\r\n", home_is_homed(n) ? "  [da home]" : "  [chua home]");
    }
}

static void cmd_speed_table(void)
{
    printf("Khop | ti so | gioi han (do)  | toc do (do/s) | gia toc (do/s2)\r\n");
    for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
        joint_t *j = joint_get(n);
        printf("  %u  | 1:%-3u | ", n, j->ratio);
        print_x10(j->min_x10); printf(" .. "); print_x10(j->max_x10);
        printf(" | "); print_x10(j->dps_x10);
        printf(" | "); print_x10(j->acc_x10); printf("\r\n");
    }
}

static void print_help(void)
{
    printf("\r\n--- LENH (goc tinh tai DAU RA khop, don vi do) ---\r\n");
    printf("  scan               quet 4 driver tren bus\r\n");
    printf("  en [n] / dis [n]   enable / disable khop n (bo trong = ca 4)\r\n");
    printf("                     CHU Y: dis khop 2 thi canh tay roi xuong theo trong luc\r\n");
    printf("  j <n> <do>         chay khop n toi goc tuyet doi (vd: j 2 45)\r\n");
    printf("  jr <n> <do>        chay khop n them mot goc (vd: jr 1 -10)\r\n");
    printf("  all <d1> <d2> <d3> <d4>  chay ca 4 khop cung bat dau, cung toi noi\r\n");
    printf("  mv <d1> <d2> <d3> <d4>   nhu all nhung giong het che do ROS nhanh (CMD_MOVE), in thoi gian, sai so driver\r\n");
    printf("  mv2 <4 goc A> <4 goc B> [lan] chay qua lai A, B de do khop 4 bam quy dao khi chinh pid / cung\r\n");
    printf("  tg [r]             mv: giam toc dai gap r lan tang toc (1..4, mac dinh 2)\r\n");
    printf("  ve0                ca 4 khop ve 0 cung luc\r\n");
    printf("  p                  doc goc thuc 4 khop\r\n");
    printf("  sp                 xem bang toc do / gioi han\r\n");
    printf("  sp <n> <do/s> [do/s2]  dat toc do (va gia toc) cho khop n\r\n");
    printf("  z <n>              lay vi tri hien tai cua khop n lam 0 do\r\n");
    printf("  x                  dung tat ca khop\r\n");
    printf("  c <n>              xoa bao ve ket truc / qua dong khop n\r\n");
    printf("  r <n>              xoa che do tu chay khi bat nguon cua driver n\r\n");
    printf("  t <n>              trang thai khop n\r\n");
    printf("  i <n> / f <n>      trang thai he thong / cau hinh driver n\r\n");
    printf("  k <n>              kiem tra encoder va hieu chuan driver n\r\n");
    printf("  b                  bat/tat in frame CAN\r\n");
    printf("  can [r]            bo dem loi CAN, so lan bus-off (r = xoa)\r\n");
    printf("  canstress [giay] [fum]  thu tai CAN; f=doc co, u=gui UART, m=khop 4 +-5 do (mo phong ROS)\r\n");
    printf("  rig <n> [gt|md] [luu]        doc / ghi he so cung (md: fw204 384, fw206 1560)\r\n");
    printf("  pid <n>                      doc PID driver\r\n");
    printf("  pid <n> v <KpTD> [KiTD] [luu]  chi doi vong toc do\r\n");
    printf("  pid <n> <KpVT1> <KpVT2> <KpTD> <KiTD> [luu]   ghi ca 4 so\r\n");
    printf("  pid <n> md [luu]             tra PID ve mac dinh\r\n");
    printf("                     khong co 'luu' = ghi tam, tat nguon driver la mat\r\n");
    printf("  tune               ghi lai bang thong so da do (tu chay khi khoi dong)\r\n");
    printf("  lsw                trang thai 4 cam bien hanh trinh\r\n");
    printf("  lsw w              theo doi cam bien lien tuc (bam phim de thoat)\r\n");
    printf("  lsj <n> <+|->      chay khop n theo chieu goc tang/giam, tu dung khi cham cam bien\r\n");
    printf("  hcw <n>            do chieu CW cua driver khop n (dien cw_pos trong home.c)\r\n");
    printf("  hcal <n> [+|-]     driver home roi do be rong vung kim loai khop n (KHONG doi goc 0)\r\n");
    printf("                     +/- = chieu tim (bo trong = theo bang dir trong home.c)\r\n");
    printf("  home [n]           home khop n, bo trong = tat ca (kem mo gripper). Bam phim bat ky de huy\r\n");
#if USE_SERVO
    printf("  o / n / u          gripper: mo / kep vat / dong het (chay cham)\r\n");
    printf("  s <us>             gripper: do rong xung 500..2500, s 0 = tha long\r\n");
#endif
    printf("  w                  khop 5 (xoay gripper): xem goc va xung\r\n");
    printf("  w <do>             khop 5 xoay toi goc (vd: w -45), gioi han -90..90\r\n");
    printf("  wu <us>            khop 5 xung tho de hieu chuan (vd: wu 1500), wu 0 = tha long\r\n");
    motor_print_help();
    mecanum_print_help();
    printf("  h                  hien danh sach lenh\r\n");
}

/* ------------------------------------------------------------------ */

/* Home ca tay: gripper ha mieng (mo dan trong luc cac khop dang home), roi home 4 khop.
 * Dung chung cho lenh "home" va CMD_HOME tu Pi (o che do ROS moi printf bi bo qua). */
home_status_t cmd_home_all(void)
{
#if USE_SERVO
    servo_move_to(GRIP_OPEN_US, GRIP_STEP_US);
    printf("Gripper: dang mo\r\n");
#endif
    home_status_t s = home_all();
    printf("Home tat ca: %s\r\n", home_status_str(s));
    if (s == HOME_OK) {
        /* Khop 5 ve 0 SAU KHI 4 khop da home (tay da thu gon). Lan dau phat xung servo nhay thang toi 0 */
        (void)wrist_move_x10(0);
        uint32_t tw = HAL_GetTick();
        while (wrist_busy() && HAL_GetTick() - tw < 2000) wrist_update();
        printf("Khop 5: ve 0 (%u us)\r\n", wrist_get_us());
    }
#if USE_SERVO
    /* cho gripper mo het neu home xong truoc (toi da khoang 3 s) */
    uint32_t t0 = HAL_GetTick();
    while (servo_get_us() != GRIP_OPEN_US && HAL_GetTick() - t0 < 3000) (void)servo_update();
    printf("Gripper: da mo (%u us)\r\n", servo_get_us());
#endif
    return s;
}

static void execute(char *cmd)
{
    char *argv[ARG_MAX];
    int   argc = 0;
    for (char *tok = strtok(cmd, " "); tok && argc < ARG_MAX; tok = strtok(NULL, " ")) argv[argc++] = tok;
    if (argc == 0) return;

    const char *c  = argv[0];
    const char *a1 = (argc > 1) ? argv[1] : NULL;
    const char *a2 = (argc > 2) ? argv[2] : NULL;
    const char *a3 = (argc > 3) ? argv[3] : NULL;
    uint8_t n;

    if (!strcmp(c, "h")) {
        print_help();
    }
    else if (!strcmp(c, "m")) {
        motor_cmd(argc, argv);
    }
    else if (!strcmp(c, "xe")) {
        mecanum_cmd(argc, argv);
    }
    else if (!strcmp(c, "scan")) {
        cmd_scan();
    }
    else if (!strcmp(c, "en") || !strcmp(c, "dis")) {
        int on = !strcmp(c, "en");
        n = 0;
        if (a1) { n = arg_joint(a1); if (!n) return; }
        joint_status_t s = joint_enable(n, on);
        if (n) jreport(on ? "Enable" : "Disable", n, s);
        else   printf("%s ca 4 khop: %s\r\n", on ? "Enable" : "Disable", joint_status_str(s));
    }
    else if (!strcmp(c, "j") || !strcmp(c, "jr")) {
        if (!(n = arg_joint(a1))) return;
        if (!a2) { printf("Thieu goc. Vi du: %s 2 45\r\n", c); return; }
        joint_t *j   = joint_get(n);
        int32_t  deg = parse_x10(a2);
        int32_t  goal = (c[1] == 'r') ? j->target_x10 + deg : deg;   /* goc dich tuyet doi */
        joint_status_t s = joint_move(n, goal);
        printf("Khop %u -> ", n); print_x10(goal);
        printf(" do: %s\r\n", joint_status_str(s));
        if (s == JOINT_ERR_LIMIT) {
            printf("  Gioi han khop %u: ", n); print_x10(j->min_x10); printf(" .. "); print_x10(j->max_x10); printf(" do\r\n");
        }
    }
    else if (!strcmp(c, "all") || !strcmp(c, "ve0")) {
        int32_t d[JOINT_COUNT] = { 0, 0, 0, 0 };
        if (!strcmp(c, "all")) {
            if (argc < 1 + JOINT_COUNT) { printf("Can du 4 goc. Vi du: all 0 45 30 0\r\n"); return; }
            for (int i = 0; i < JOINT_COUNT; i++) d[i] = parse_x10(argv[1 + i]);
        }
        joint_status_t s = joint_move_all(d);
        printf("Ca 4 khop -> ");
        for (int i = 0; i < JOINT_COUNT; i++) { print_x10(d[i]); printf(i < JOINT_COUNT - 1 ? " / " : " do: "); }
        printf("%s\r\n", joint_status_str(s));
    }
    else if (!strcmp(c, "mv")) {
        /* mv d1 d2 d3 d4: buoc lon DRIVER TU CHAY nhu CMD_MOVE tu Pi (12/12/2026). Xem run_mv */
        int32_t d[JOINT_COUNT];
        if (argc < 1 + JOINT_COUNT) { printf("Can du 4 goc. Vi du: mv 0 49 -37 12\r\n"); return; }
        for (int i = 0; i < JOINT_COUNT; i++) d[i] = parse_x10(argv[1 + i]);
        run_mv(d);
    }
    else if (!strcmp(c, "tg")) {
        /* tg [r]: giam toc dai gap r lan tang toc cho mv / mv2 (1 = hinh thang deu nhu 12/12) */
        if (a1) {
            float r = (float)parse_x10(a1) / 10.0f;
            if (r < 1.0f || r > 4.0f) { printf("r phai trong 1..4\r\n"); return; }
            mv_tl_giam = r;
        }
        printf("mv: giam toc dai gap "); print_x10((int32_t)(mv_tl_giam * 10.0f + 0.5f)); printf(" lan tang toc\r\n");
    }
    else if (!strcmp(c, "mv2")) {
        /* mv2 <4 goc A> <4 goc B> [so lan]: chay qua lai A -> B -> A ... de do khop bam quy dao khi chinh PID */
        int32_t A[JOINT_COUNT], B[JOINT_COUNT];
        if (argc < 1 + 2 * JOINT_COUNT) { printf("Vi du: mv2 0 45 -40.5 4.7  0 51 -37 14.2  3\r\n"); return; }
        for (int i = 0; i < JOINT_COUNT; i++) { A[i] = parse_x10(argv[1 + i]); B[i] = parse_x10(argv[5 + i]); }
        int lan = (argc > 9) ? atoi(argv[9]) : 2;
        if (lan < 1) lan = 1;
        if (lan > 20) lan = 20;
        for (int k = 0; k < lan; k++) {
            printf("--- Lan %d: A ---\r\n", k + 1);
            if (!run_mv(A)) break;
            HAL_Delay(300);
            printf("--- Lan %d: B ---\r\n", k + 1);
            if (!run_mv(B)) break;
            HAL_Delay(300);
        }
    }
    else if (!strcmp(c, "p")) {
        cmd_positions();
    }
    else if (!strcmp(c, "sp")) {
        if (!a1) { cmd_speed_table(); return; }
        if (!(n = arg_joint(a1))) return;
        if (!a2) { printf("Thieu toc do. Vi du: sp 2 10 10\r\n"); return; }
        int32_t v = parse_x10(a2), a = a3 ? parse_x10(a3) : 0;
        if (v <= 0 || v > 65535 || a < 0 || a > 65535) { printf("Gia tri khong hop le\r\n"); return; }
        jreport("Dat toc do", n, joint_set_speed(n, (uint16_t)v, (uint16_t)a));
        cmd_speed_table();
    }
    else if (!strcmp(c, "z")) {
        if (!(n = arg_joint(a1))) return;
        jreport("Dat diem 0", n, joint_zero_here(n));
    }
    else if (!strcmp(c, "x")) {
        joint_stop_all();
        printf("Da gui lenh dung toi ca 4 khop\r\n");
    }
    else if (!strcmp(c, "c")) {
        if (!(n = arg_joint(a1))) return;
        report("Xoa bao ve", zdt_clear_protection(joint_get(n)->addr));
    }
    else if (!strcmp(c, "r")) {
        if (!(n = arg_joint(a1))) return;
        report("Xoa che do tu chay khi bat nguon", zdt_clear_autorun(joint_get(n)->addr));
    }
    else if (!strcmp(c, "t")) {
        if (!(n = arg_joint(a1))) return;
        uint8_t f;
        zdt_status_t s = zdt_read_flags(joint_get(n)->addr, &f);
        if (s == ZDT_OK) {
            printf("Khop %u, trang thai 0x%02X: %s, %s%s%s\r\n", n, f,
                   (f & ZDT_FLAG_ENABLED) ? "dang enable" : "chua enable",
                   (f & ZDT_FLAG_REACHED) ? "da toi noi" : "chua toi noi",
                   (f & ZDT_FLAG_STALL) ? ", DANG KET TRUC" : "",
                   (f & ZDT_FLAG_STALL_PROT) ? ", DA BAO VE KET TRUC (go c n)" : "");
        } else report("Doc trang thai", s);
    }
    else if (!strcmp(c, "i")) {
        if (!(n = arg_joint(a1))) return;
        show_status(joint_get(n)->addr);
    }
    else if (!strcmp(c, "f")) {
        if (!(n = arg_joint(a1))) return;
        show_config(joint_get(n)->addr);
    }
    else if (!strcmp(c, "k")) {
        if (!(n = arg_joint(a1))) return;
        uint8_t f;
        zdt_status_t s = zdt_read_home_flags(joint_get(n)->addr, &f);
        if (s == ZDT_OK) printf("Khop %u, he thong 0x%02X: encoder %s, hieu chuan %s\r\n", n, f,
                                (f & 0x01) ? "OK" : "LOI", (f & 0x02) ? "DA CO" : "CHUA CO");
        else report("Doc co he thong", s);
    }
    else if (!strcmp(c, "tune")) {
        apply_tuning();
    }
    else if (!strcmp(c, "lsw")) {
        cmd_lsw(a1 && !strcmp(a1, "w"));
    }
    else if (!strcmp(c, "lsj")) {
        if (!(n = arg_joint(a1))) return;
        if (!a2 || (a2[0] != '+' && a2[0] != '-')) { printf("Vi du: lsj 4 -   (chay goc giam toi khi cham cam bien)\r\n"); return; }
        int32_t deg;
        printf("Khop %u chay %s toi khi cham cam bien (bam phim bat ky de dung)\r\n", n, a2[0] == '+' ? "goc tang" : "goc giam");
        home_status_t s = home_jog_to_sensor(n, a2[0] == '+' ? 1 : -1, &deg);
        if (s == HOME_OK) {
            printf("Cham cam bien khop %u tai ", n); print_x10(deg);
            printf(" do  ->  dir = %s1 trong home.c\r\n", a2[0] == '+' ? "+" : "-");
        } else if (s == HOME_ERR_STUCK_ON) {
            printf("Cam bien khop %u dang tac dong san. Lui ra truoc (vd: jr %u 5) roi thu lai\r\n", n, n);
        } else {
            printf("lsj khop %u: %s\r\n", n, home_status_str(s));
        }
    }
    else if (!strcmp(c, "hcw")) {
        if (!(n = arg_joint(a1))) return;
        int8_t cw;
        printf("Khop %u: thu lenh home CW cua driver 0.5 s (bam phim de huy)\r\n", n);
        home_status_t s = home_probe_cw(n, &cw);
        if (s == HOME_OK) printf("Khop %u: CW lam vi tri dong co %s -> dien cw_pos = %d trong home.c\r\n",
                                 n, cw > 0 ? "TANG" : "GIAM", cw);
        else if (s == HOME_ERR_STUCK_ON) printf("Khop %u dang tren cam bien. Lui ra truoc (vd: jr %u 10)\r\n", n, n);
        else printf("hcw khop %u: %s\r\n", n, home_status_str(s));
    }
    else if (!strcmp(c, "w")) {
        if (!a1) {
            printf("Khop 5: "); print_x10(wrist_get_x10());
            printf(" do, xung %u us%s\r\n", wrist_get_us(), wrist_get_us() ? "" : " (chua phat xung)");
            return;
        }
        int32_t d = (int32_t)(atof(a1) * 10.0f + (atof(a1) >= 0 ? 0.5f : -0.5f));
        if (wrist_move_x10(d)) { printf("Khop 5 toi "); print_x10(d); printf(" do\r\n"); }
        else printf("Khop 5: goc ngoai gioi han -90..90 do\r\n");
    }
    else if (!strcmp(c, "wu")) {
        if (!a1) { printf("Khop 5 dang o %u us\r\n", wrist_get_us()); return; }
        wrist_set_us((uint16_t)atoi(a1));
        printf("Khop 5: %u us\r\n", wrist_get_us());
    }
    else if (!strcmp(c, "hcal")) {
        if (!(n = arg_joint(a1))) return;
        int32_t deg, band;
        int8_t  dov = (a2 && a2[0] == '+') ? 1 : (a2 && a2[0] == '-') ? -1 : 0;   /* hcal <n> [+|-] */
        printf("Do cam bien khop %u%s (bam phim bat ky de huy)\r\n", n,
               dov > 0 ? ", chieu goc tang" : dov < 0 ? ", chieu goc giam" : ", chieu theo bang");
        home_status_t s = home_measure(n, dov, &deg, &band);
        if (s == HOME_OK) {
            printf("Khop %u: mep gan tai ", n); print_x10(deg);
            printf(" do (tinh tu giua vung kim loai), be rong vung kim loai "); print_x10(band);
            printf(" do\r\n  -> dien ");
            if (dov) printf("dir = %s1, ", dov > 0 ? "+" : "-");
            printf("home_x10 = %ld, band_x10 = %ld cho khop %u trong home.c\r\n", (long)deg, (long)band, n);
        } else if (s == HOME_ERR_STUCK_ON) {
            printf("Khop %u dang tren cam bien. Dua ve phia binh thuong truoc (vd: jr %u 5 hoac jr %u -5)\r\n", n, n, n);
        } else {
            printf("hcal khop %u: %s\r\n", n, home_status_str(s));
        }
    }
    else if (!strcmp(c, "home")) {
        home_status_t s;
        if (a1) {
            if (!(n = arg_joint(a1))) return;
            s = home_joint(n);
            printf("Home khop %u: %s\r\n", n, home_status_str(s));
        } else {
            s = cmd_home_all();
        }
        if (s == HOME_OK) cmd_positions();
    }
    else if (!strcmp(c, "rig")) {
        cmd_rig(argc, argv);
    }
    else if (!strcmp(c, "pid")) {
        cmd_pid(argc, argv);
    }
    else if (!strcmp(c, "b")) {
        zdt_debug = !zdt_debug;
        printf("In frame CAN: %s\r\n", zdt_debug ? "BAT" : "TAT");
    }
    else if (!strcmp(c, "canstress")) {
        /* Thu tai bus CAN o che do console, khong qua ROS.
         *   canstress [giay]          doc vi tri 4 khop nhanh nhat co the
         *   canstress [giay] [f][u][m] mo phong tung phan cua chu ky ROS 20 ms:
         *       f = doc co trang thai 1 khop / chu ky (nhu ros_link)
         *       u = gui 29 byte qua UART moi chu ky (nhu goi STATE gui Pi)
         *       m = khop 4 chay qua lai +-5 do bang joint_stream (nhu lenh tu Pi)
         * Them dan tung chu de tim phan nao gay loi CAN. */
        uint32_t sec = a1 ? (uint32_t)atoi(a1) : 20u;
        if (sec == 0u || sec > 300u) sec = 20u;
        const char *opt = a2 ? a2 : "";
        uint8_t o_f = (strchr(opt, 'f') != NULL), o_u = (strchr(opt, 'u') != NULL), o_m = (strchr(opt, 'm') != NULL);
        uint8_t ros_like = (uint8_t)(o_f || o_u || o_m);
        printf("canstress %lu s, che do %s%s%s%s (bam phim bat ky de dung)\r\n", (unsigned long)sec,
               ros_like ? "chu ky 20 ms:" : "doc lien tuc", o_f ? " +co" : "", o_u ? " +UART" : "", o_m ? " +khop4" : "");
        int32_t base4 = 0;
        if (o_m) {
            (void)joint_enable(4, 1);
            if (joint_read(4, &base4) != JOINT_OK) { printf("Khong doc duoc khop 4\r\n"); return; }
            joint_set_target(4, base4);
        }
        static const uint8_t junk[29] = {0};
        bsp_can_clear_diag();
        uint32_t t0 = HAL_GetTick(), ok = 0, fail = 0, last_print = t0, next = t0, k = 0;
        uint8_t key, rr = 0, stop = 0;
        link_flush_input();               /* bo ky tu xuong dong con sot cua lenh vua go */
        while (!stop && HAL_GetTick() - t0 < sec * 1000u) {
            if (ros_like) {
                while ((int32_t)(HAL_GetTick() - next) < 0) {
                    link_task();
                    if (link_get(&key, NULL) && key != '\r' && key != '\n') { stop = 1; break; }
                }
                if (stop) break;
                next += 20u;
                if (o_m) {                /* song tam giac +-5 do, chu ky 2 s */
                    uint32_t ph = k % 100u;
                    int32_t tri = (int32_t)(ph < 50u ? ph : 100u - ph);
                    if (joint_stream(4, base4 - 50 + tri * 2, 20u) != JOINT_OK) fail++;
                    k++;
                }
            }
            for (uint8_t n = 1; n <= JOINT_COUNT; n++) {
                int32_t v;
                if (joint_read(n, &v) == JOINT_OK) ok++; else fail++;
            }
            if (o_f) {
                uint8_t fl;
                joint_t *j = joint_get((uint8_t)(rr + 1u));
                if (j && zdt_read_flags(j->addr, &fl) != ZDT_OK) fail++;
                rr = (uint8_t)((rr + 1u) % JOINT_COUNT);
                (void)zdt_poll_reached();
            }
            if (o_u) link_test_write(junk, sizeof junk);      /* ghi ra ca USB va UART */
            if (HAL_GetTick() - last_print >= 2000u) {
                last_print = HAL_GetTick();
                bsp_can_diag_t d; bsp_can_get_diag(&d);
                printf("  %lu s: doc OK %lu, loi %lu, bus-off %lu\r\n",
                       (unsigned long)((last_print - t0) / 1000u), (unsigned long)ok,
                       (unsigned long)fail, (unsigned long)d.busoff_count);
            }
            link_task();
            if (!ros_like && link_get(&key, NULL) && key != '\r' && key != '\n') break;
        }
        if (o_m) (void)joint_stream(4, base4, 200u);   /* tra khop 4 ve cho cu */
        uint32_t ms = HAL_GetTick() - t0;
        bsp_can_diag_t d;
        bsp_can_get_diag(&d);
        printf("Ket qua: %lu lan doc trong %lu ms (%lu lan/s), loi %lu\r\n",
               (unsigned long)(ok + fail), (unsigned long)ms,
               (unsigned long)(ms ? (ok + fail) * 1000u / ms : 0u), (unsigned long)fail);
        printf("CAN: TEC %u  REC %u | bus-off %lu lan | tong loi %lu\r\n",
               d.tec, d.rec, (unsigned long)d.busoff_count, (unsigned long)d.err_total);
        printf("  loai loi: stuff %lu, form %lu, ACK %lu, bit1 %lu, bit0 %lu, CRC %lu\r\n",
               (unsigned long)d.lec[1], (unsigned long)d.lec[2], (unsigned long)d.lec[3],
               (unsigned long)d.lec[4], (unsigned long)d.lec[5], (unsigned long)d.lec[6]);
    }
    else if (!strcmp(c, "can")) {
        if (a1 && !strcmp(a1, "r")) { bsp_can_clear_diag(); printf("Da xoa bo dem loi CAN\r\n"); return; }
        bsp_can_diag_t d;
        bsp_can_get_diag(&d);
        printf("CAN: TEC %u  REC %u  %s | bus-off %lu lan | tong loi %lu\r\n",
               d.tec, d.rec, d.busoff_now ? "BUS-OFF" : (d.passive ? "error-passive" : "binh thuong"),
               (unsigned long)d.busoff_count, (unsigned long)d.err_total);
        printf("  loai loi: stuff %lu, form %lu, ACK %lu, bit1 %lu, bit0 %lu, CRC %lu\r\n",
               (unsigned long)d.lec[1], (unsigned long)d.lec[2], (unsigned long)d.lec[3],
               (unsigned long)d.lec[4], (unsigned long)d.lec[5], (unsigned long)d.lec[6]);
    }
#if USE_SERVO
    else if (!strcmp(c, "o")) {
        servo_move_to(GRIP_OPEN_US, GRIP_STEP_US);
        printf("Gripper: dang mo, toi %u us\r\n", GRIP_OPEN_US);
    }
    else if (!strcmp(c, "n")) {
        servo_move_to(GRIP_HOLD_US, GRIP_STEP_US);
        printf("Gripper: dang kep vat, toi %u us\r\n", GRIP_HOLD_US);
    }
    else if (!strcmp(c, "u")) {
        servo_move_to(GRIP_CLOSE_US, GRIP_STEP_US);
        printf("Gripper: dang dong het, toi %u us\r\n", GRIP_CLOSE_US);
    }
    else if (!strcmp(c, "s")) {
        if (!a1) { printf("Servo dang o %u us\r\n", servo_get_us()); return; }
        servo_set_us((uint16_t)atoi(a1));
        printf("Servo: %u us\r\n", servo_get_us());
    }
#endif
    else {
        printf("Khong hieu lenh '%s'. Go h de xem danh sach.\r\n", c);
    }
}

void cmd_uart_init(void)
{
    line_len = 0;
    home_init(uart_key_abort);
    print_help();
    cmd_scan();
    apply_tuning();
    printf("Neu bao loi: bat 24 V roi go 'tune'. Tat bat lai 24 V ma STM32 van chay cung phai go 'tune'.\r\n");
    printf("> ");
}

void cmd_uart_poll(void)
{
    wrist_update();         /* khop 5 chay cham, ca che do console lan ROS */
    motor_task();           /* banh xe: thong bao het gio / ket truc */
    mecanum_task();         /* xe 4 banh: tu dung, bao toi noi */

    /* CHE DO ROS: chi chuyen byte cho ros_link, khong printf (se lam hong goi nhi phan) */
    if (ros_link_active()) {
        uint8_t b;
        while (link_get_ros(&b)) (void)ros_link_feed(b);
        return;
    }

#if USE_SERVO
    if (servo_update()) printf("\r\n[Gripper da toi %u us]\r\n> ", servo_get_us());
#endif

    home_sensor_update();   /* giu bo loc cam bien hanh trinh luon moi */

    uint8_t addr = zdt_poll_reached();
    if (addr) printf("\r\n[Khop %u da toi vi tri]\r\n> ", addr);

    /* Byte tu USB (uu tien) hoac UART. Goi nhi phan tu Pi den duong nao thi ROS chay tren duong do */
    uint8_t b;
    while (link_get(&b, NULL)) {
        if (ros_link_feed(b)) {                 /* byte cua goi nhi phan tu Pi */
            if (ros_link_active()) return;      /* vua vao che do ROS */
            continue;
        }
        char ch = (char)b;

        if (ch == '\r' || ch == '\n') {
            if (line_len > 0) {
                line[line_len] = '\0';
                printf("\r\n");
                execute(line);
                line_len = 0;
                printf("> ");
            }
        } else if ((ch == '\b' || ch == 0x7F) && line_len > 0) {
            line_len--;
            printf("\b \b");
        } else if (line_len < LINE_MAX - 1 && ch >= ' ' && ch <= '~') {
            line[line_len++] = ch;
            putchar(ch);
        }
    }
}
