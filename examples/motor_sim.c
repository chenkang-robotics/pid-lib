/**
 * @file    motor_sim.c
 * @brief   PID 库验证程序 —— 在 PC 上模拟"带纯延时的一阶惯性"被控对象
 *
 * 为什么要有这个文件？
 *   算法库不能只靠"我觉得对"，必须有可复现的验证手段。真实电机不方便反复试，
 *   但一阶惯性 + 纯延时已经能反映 80% 的工程现象（超调、振荡、积分饱和、跟踪滞后）。
 *   调参前先在仿真里跑一遍，上实机就少炸几次。
 *
 * 对象模型（两级惯性串联，更接近真实电机）：
 *   第一级  y1 += (K*u[k-d] - y1) * dt / T1    电气/电流环惯性
 *   第二级  y  += (y1 - y) * dt / T2           机械惯量
 *   K  = 2.0     增益
 *   T1 = 0.05s   电气时间常数
 *   T2 = 0.35s   机械时间常数
 *   d  = 20 拍   纯延时（模拟通信 + 采样 + 机械响应滞后）
 *
 * 两部分实验：
 *   Part A  阶跃响应：P / PI / PID / 积分饱和 / 抗积分饱和
 *   Part B  正弦跟踪：有无速度前馈的跟踪误差对比
 *
 * 输出：终端 ASCII 曲线 + 指标表，并导出 pid_step.csv / pid_track.csv
 *
 * @author 陈康
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifdef _WIN32
#include <windows.h>
#endif

#include "pid.h"

/* ------------------------------------------------------------------ */
/* 配置                                                                */
/* ------------------------------------------------------------------ */

#define STEP_DT     0.001f      /* 采样周期 1ms */
#define STEP_N      5000        /* 阶跃仿真 5 秒 */

#define TRACK_DT    0.001f
#define TRACK_N     3000        /* 跟踪仿真 3 秒 */
#define TRACK_A     0.5f        /* 正弦幅值 */
#define TRACK_F     0.5f        /* 正弦频率 Hz */

#define MOTOR_K     2.0f        /* 对象增益 */
#define MOTOR_T1    0.05f       /* 电气时间常数 s */
#define MOTOR_T2    0.35f       /* 机械时间常数 s */
#define MOTOR_DELAY 20          /* 纯延时拍数 */

#define PLOT_ROWS   13
#define PLOT_COLS   40

#define NUM_STEP    6

static const char *g_name[NUM_STEP] = {
    "P     仅比例  kp=2.0",
    "PI    加积分  ki=6",
    "PID   加微分  kd=0.08  D低通=0.3",
    "PID   两道全关  积分可涨到+/-10",
    "PID   只留积分限幅  上限0.6",
    "PID   两道全开  上限0.6 + 条件积分"
};

/* ------------------------------------------------------------------ */
/* 虚拟被控对象                                                        */
/* ------------------------------------------------------------------ */

typedef struct {
    float y1;                       /* 第一级输出 */
    float y;                        /* 第二级输出（真正被控量）*/
    float buf[MOTOR_DELAY];
    int   idx;
} motor_t;

static void motor_init(motor_t *m)
{
    int i;
    m->y1  = 0.0f;
    m->y   = 0.0f;
    m->idx = 0;
    for (i = 0; i < MOTOR_DELAY; i++) {
        m->buf[i] = 0.0f;
    }
}

static float motor_step(motor_t *m, float u, float dt)
{
    float u_delayed = m->buf[m->idx];
    m->buf[m->idx]  = u;
    m->idx          = (m->idx + 1) % MOTOR_DELAY;

    /* 第一级：电气/电流环 —— 输入电压到力矩，有电磁惯性 */
    m->y1 += (MOTOR_K * u_delayed - m->y1) * dt / MOTOR_T1;
    /* 第二级：机械惯量 —— 力矩到转速/位置 */
    m->y  += (m->y1 - m->y) * dt / MOTOR_T2;

    return m->y;
}

/* ------------------------------------------------------------------ */
/* 性能指标                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    float overshoot;
    float rise_time;
    float settle_time;
    float ss_err;
} metric_t;

static metric_t calc_metric(const float *y, int n, float sp, float dt)
{
    metric_t m;
    float peak = y[0];
    float band = 0.02f * sp;
    int   i, rise = -1, last_out = 0;

    for (i = 0; i < n; i++) {
        if (y[i] > peak) {
            peak = y[i];
        }
        if (rise < 0 && y[i] >= 0.9f * sp) {
            rise = i;
        }
        if (fabsf(y[i] - sp) > band) {
            last_out = i;
        }
    }

    m.overshoot = (peak - sp) / sp * 100.0f;
    if (m.overshoot < 0.0f) {
        m.overshoot = 0.0f;
    }
    m.rise_time   = (rise >= 0) ? rise * dt : -1.0f;
    m.settle_time = last_out * dt;
    m.ss_err      = sp - y[n - 1];
    return m;
}

/* ------------------------------------------------------------------ */
/* ASCII 曲线（单条数据 + 一条参考线）                                 */
/* ------------------------------------------------------------------ */

static void plot(const char *title, const float *y, int n,
                 float ylo, float yhi, float ref, float tmax)
{
    char canvas[PLOT_ROWS][PLOT_COLS];
    int  r, c;
    int  step = (n + PLOT_COLS - 1) / PLOT_COLS;
    int  ref_row;

    for (r = 0; r < PLOT_ROWS; r++) {
        for (c = 0; c < PLOT_COLS; c++) {
            canvas[r][c] = ' ';
        }
    }

    /* 参考线：目标值 */
    ref_row = (int)((yhi - ref) / (yhi - ylo) * (PLOT_ROWS - 1) + 0.5f);
    if (ref_row < 0) { ref_row = 0; }
    if (ref_row >= PLOT_ROWS) { ref_row = PLOT_ROWS - 1; }
    for (c = 0; c < PLOT_COLS; c++) {
        canvas[ref_row][c] = '-';
    }

    for (c = 0; c < PLOT_COLS; c++) {
        int   s = c * step;
        int   mid = s + step / 2;
        float v;
        int   rr;

        if (s >= n) {
            break;
        }
        v  = y[(mid < n) ? mid : s];
        rr = (int)((yhi - v) / (yhi - ylo) * (PLOT_ROWS - 1) + 0.5f);
        if (rr < 0) { rr = 0; }
        if (rr >= PLOT_ROWS) { rr = PLOT_ROWS - 1; }
        canvas[rr][c] = '*';
    }

    printf("\n  %s\n", title);
    printf("  +");
    for (c = 0; c < PLOT_COLS; c++) { printf("-"); }
    printf("+\n");

    for (r = 0; r < PLOT_ROWS; r++) {
        char line[PLOT_COLS + 1];

        for (c = 0; c < PLOT_COLS; c++) {
            line[c] = canvas[r][c];
        }
        line[PLOT_COLS] = '\0';
        printf("  |%s| %6.2f\n", line, yhi - (yhi - ylo) * (float)r / (PLOT_ROWS - 1));
    }

    printf("  +");
    for (c = 0; c < PLOT_COLS; c++) { printf("-"); }
    printf("+\n");
    printf("   0s");
    for (c = 0; c < PLOT_COLS - 9; c++) { putchar(' '); }
    printf("%.1fs\n", tmax);
}

/* ------------------------------------------------------------------ */
/* Part A：阶跃响应                                                    */
/* ------------------------------------------------------------------ */

static void simulate_step(pid_t *p, float *y_out, float sp, int n, float dt)
{
    motor_t m;
    int     k;

    motor_init(&m);
    pid_reset(p);

    for (k = 0; k < n; k++) {
        float u = pid_update(p, sp, m.y);
        y_out[k] = motor_step(&m, u, dt);
    }
}

/* ------------------------------------------------------------------ */
/* Part B：正弦跟踪（验证前馈）                                        */
/* ------------------------------------------------------------------ */

static void simulate_track(pid_t *p, float *y_out, float *err_out,
                           int n, float dt, float amp, float hz, int use_ff)
{
    motor_t m;
    float   w = 2.0f * 3.14159265f * hz;
    int     k;

    motor_init(&m);
    pid_reset(p);

    for (k = 0; k < n; k++) {
        float t   = (float)k * dt;
        float sp  = amp * sinf(w * t);
        float dsp = amp * w * cosf(w * t);   /* 目标的解析导数 */
        float u;

        if (use_ff) {
            u = pid_update_ex(p, sp, m.y, dsp);
        } else {
            u = pid_update(p, sp, m.y);
        }
        y_out[k]   = motor_step(&m, u, dt);
        err_out[k] = sp - y_out[k];
    }
}

/* ------------------------------------------------------------------ */
/* 主程序                                                              */
/* ------------------------------------------------------------------ */

static float g_y[NUM_STEP][STEP_N];
static float g_track_y[2][TRACK_N];
static float g_track_e[2][TRACK_N];

int main(void)
{
#ifdef _WIN32
    /* Windows 控制台默认用 GBK，中文会乱码；这里强制切成 UTF-8 */
    SetConsoleOutputCP(CP_UTF8);
#endif

    const float sp = 1.0f;
    const int   n  = STEP_N;
    const float dt = STEP_DT;
    pid_t       pid;
    int         i, k;
    FILE       *fp;

    printf("\n");
    printf("============================================================\n");
    printf(" PID 库验证  对象 K=%.1f  T1=%.2fs  T2=%.2fs  延时=%dms  采样=%.0fms\n",
           MOTOR_K, MOTOR_T1, MOTOR_T2, MOTOR_DELAY, dt * 1000.0f);
    printf("============================================================\n");

    /* ---------- [1] 纯 P：一定留静差 ---------- */
    /* 输出限幅放宽到 5，先保证不饱和，这样对比的才是"控制律本身" */
    pid_init(&pid, 4.0f, 0.0f, 0.0f, dt);
    pid_set_output_limit(&pid, 0.0f, 5.0f);
    simulate_step(&pid, g_y[0], sp, n, dt);

    /* ---------- [2] PI：积分消静差，但会有超调 ---------- */
    pid_init(&pid, 2.0f, 12.0f, 0.0f, dt);
    pid_set_output_limit(&pid, 0.0f, 5.0f);
    simulate_step(&pid, g_y[1], sp, n, dt);

    /* ---------- [3] PID：同样的 P、I，只多一个微分项 ---------- */
    /* 注意 kd 不能盲目加大：过大的 kd 会让输出在上升沿被压到 0，
       形成 bang-bang 式抖动，超调反而变大。kd 有最优区间。 */
    pid_init(&pid, 3.0f, 12.0f, 0.08f, dt);
    pid_set_output_limit(&pid, 0.0f, 5.0f);
    pid_set_d_lpf(&pid, 0.3f);
    simulate_step(&pid, g_y[2], sp, n, dt);

    /* ---------- [4] 两道全关：积分积到爆表 ---------- */
    /* 稳态只要 u=0.5，但启动瞬间误差 1.0，P 项就是 2.0，远超 0.6 的限幅，
       于是输出被钉在 0.6，误差却长时间存在 —— 积分器持续累积，积到很深，
       等目标接近时退不下来，冲出一个大鼓包。 */
    pid_init(&pid, 2.0f, 20.0f, 0.0f, dt);
    pid_set_output_limit(&pid, 0.0f, 0.6f);
    pid_set_integral_limit(&pid, -10.0f, 10.0f);   /* 上限放到 10，基本等于不管 */
    pid_set_antiwindup(&pid, 0);                   /* 条件积分也关掉 */
    simulate_step(&pid, g_y[3], sp, n, dt);

    /* ---------- [5] 只留积分限幅：条件积分关掉 ---------- */
    /* 积分最多攒到 0.6，攒满就顶住。输出仍被这 0.6 撑满，
       所以还有明显超调，但比完全失控好得多。 */
    pid_init(&pid, 2.0f, 20.0f, 0.0f, dt);
    pid_set_output_limit(&pid, 0.0f, 0.6f);
    pid_set_integral_limit(&pid, 0.0f, 0.6f);
    pid_set_antiwindup(&pid, 0);
    simulate_step(&pid, g_y[4], sp, n, dt);

    /* ---------- [6] 两道全开 ---------- */
    pid_init(&pid, 2.0f, 20.0f, 0.0f, dt);
    pid_set_output_limit(&pid, 0.0f, 0.6f);
    pid_set_integral_limit(&pid, 0.0f, 0.6f);
    pid_set_antiwindup(&pid, 1);
    simulate_step(&pid, g_y[5], sp, n, dt);

    /* ---------- Part A 输出 ---------- */
    for (i = 0; i < NUM_STEP; i++) {
        plot(g_name[i], g_y[i], n, 0.0f, 1.5f, sp, (float)(n - 1) * dt);
    }

    printf("\n  ---------------- 阶跃响应指标 ----------------\n");
    for (i = 0; i < NUM_STEP; i++) {
        metric_t mt = calc_metric(g_y[i], n, sp, dt);
        char rt[16], st[16];

        if (mt.rise_time < 0.0f) { strcpy(rt, "--"); }
        else { sprintf(rt, "%.3fs", mt.rise_time); }

        if (mt.settle_time < 0.0f) { strcpy(st, "--"); }
        else { sprintf(st, "%.3fs", mt.settle_time); }

        printf("  [%d] %s\n", i + 1, g_name[i]);
        printf("      超调 %6.2f%%   上升 %-8s 调节 %-8s 静差 %8.4f\n",
               mt.overshoot, rt, st, mt.ss_err);
    }

    {
        metric_t a = calc_metric(g_y[3], n, sp, dt);    /* 两道全关 */
        metric_t b = calc_metric(g_y[4], n, sp, dt);    /* 只留限幅 */
        metric_t c = calc_metric(g_y[5], n, sp, dt);    /* 两道全开 */
        printf("\n  >> 抗饱和三档对比：超调 %.1f%% -> %.1f%% -> %.1f%%\n",
               a.overshoot, b.overshoot, c.overshoot);
        printf("     全关 -> 只留限幅 -> 两道全开；调节时间 %.2fs -> %.2fs -> %.2fs\n",
               a.settle_time, b.settle_time, c.settle_time);
    }

    /* ---------- Part B：前馈跟踪 ---------- */
    printf("\n\n============================================================\n");
    printf(" Part B  正弦跟踪  幅值%.1f  频率%.1fHz  速度前馈增益 = (T1+T2)/K = %.2f\n",
           TRACK_A, TRACK_F, (MOTOR_T1 + MOTOR_T2) / MOTOR_K);
    printf("============================================================\n");

    /* 无前馈 */
    pid_init(&pid, 2.0f, 8.0f, 0.02f, TRACK_DT);
    pid_set_output_limit(&pid, -5.0f, 5.0f);
    pid_set_d_lpf(&pid, 0.3f);
    simulate_track(&pid, g_track_y[0], g_track_e[0], TRACK_N, TRACK_DT,
                   TRACK_A, TRACK_F, 0);

    /* 有前馈：速度前馈增益 = T/K，这是对象逆模型里的动态项 */
    pid_init(&pid, 2.0f, 8.0f, 0.02f, TRACK_DT);
    pid_set_output_limit(&pid, -5.0f, 5.0f);
    pid_set_d_lpf(&pid, 0.3f);
    pid_set_feedforward(&pid, (MOTOR_T1 + MOTOR_T2) / MOTOR_K);
    simulate_track(&pid, g_track_y[1], g_track_e[1], TRACK_N, TRACK_DT,
                   TRACK_A, TRACK_F, 1);

    plot("跟踪误差：无前馈", g_track_e[0], TRACK_N, -0.30f, 0.10f, 0.0f,
         (float)(TRACK_N - 1) * TRACK_DT);
    plot("跟踪误差：加速度(速度)前馈", g_track_e[1], TRACK_N, -0.30f, 0.10f, 0.0f,
         (float)(TRACK_N - 1) * TRACK_DT);

    {
        float rms0 = 0.0f, rms1 = 0.0f, pk0 = 0.0f, pk1 = 0.0f;
        for (k = 0; k < TRACK_N; k++) {
            rms0 += g_track_e[0][k] * g_track_e[0][k];
            rms1 += g_track_e[1][k] * g_track_e[1][k];
            if (fabsf(g_track_e[0][k]) > pk0) { pk0 = fabsf(g_track_e[0][k]); }
            if (fabsf(g_track_e[1][k]) > pk1) { pk1 = fabsf(g_track_e[1][k]); }
        }
        rms0 = sqrtf(rms0 / (float)TRACK_N);
        rms1 = sqrtf(rms1 / (float)TRACK_N);

        printf("\n  ---------------- 跟踪误差 ----------------\n");
        printf("  无前馈      RMS = %.4f   峰值 = %.4f\n", rms0, pk0);
        printf("  加前馈      RMS = %.4f   峰值 = %.4f\n", rms1, pk1);
        printf("  误差降低    %.1f%%\n", (1.0f - rms1 / rms0) * 100.0f);
    }

    /* ---------- 导出 CSV ---------- */
    fp = fopen("pid_step.csv", "w");
    if (fp != NULL) {
        fprintf(fp, "t,sp");
        for (i = 0; i < NUM_STEP; i++) { fprintf(fp, ",case%d", i + 1); }
        fprintf(fp, "\n");
        for (k = 0; k < n; k++) {
            fprintf(fp, "%.4f,%.4f", (float)k * dt, sp);
            for (i = 0; i < NUM_STEP; i++) { fprintf(fp, ",%.6f", g_y[i][k]); }
            fprintf(fp, "\n");
        }
        fclose(fp);
    }

    fp = fopen("pid_track.csv", "w");
    if (fp != NULL) {
        fprintf(fp, "t,err_noff,err_ff\n");
        for (k = 0; k < TRACK_N; k++) {
            fprintf(fp, "%.4f,%.6f,%.6f\n", (float)k * TRACK_DT,
                    g_track_e[0][k], g_track_e[1][k]);
        }
        fclose(fp);
    }

    printf("\n  数据已导出：pid_step.csv / pid_track.csv\n\n");

    /* ==================== Part C  微分先行对比 ==================== */
    {
        const float kd_demo = 2.00f;    /* ← 改这个数做实验，比如改成 2.00f */
        const float dt_demo = 0.001f;
        float sp_d = 0.0f, fb_d = 0.0f, fb_pv = 0.0f, e_pv = 0.0f;
        float pk_err = 0.0f, pk_fb = 0.0f;
        int kk;

        for (kk = 0; kk < 3000; kk++) {
            float t = (float)kk * dt_demo;
            float e, d_err, d_fb;

            if (t >= 0.20f) {
                sp_d = 1.0f;            /* 0.2s 时指令突变 0 -> 1.0 */
            }

            e = sp_d - fb_d;

            d_err = kd_demo * (e - e_pv) / dt_demo;             /* [A] 对误差微分 */
            d_fb = -kd_demo * (fb_d - fb_pv) / dt_demo;         /* [B] 微分先行 */

            if (fabsf(d_err) > fabsf(pk_err)) {
                pk_err = d_err;
            }
            if (fabsf(d_fb) > fabsf(pk_fb)) {
                pk_fb = d_fb;
            }

            e_pv  = e;
            fb_pv = fb_d;
            fb_d += (sp_d - fb_d) * dt_demo / 0.10f;            /* 对象：一阶惯性 T=0.1s */
        }

        printf("\n\n============================================================\n");
        printf(" Part C  微分先行对比：设定值阶跃时，D 项会炸多大\n");
        printf("============================================================\n");
        printf(" 场景：目标 0 -> 1.0 突变   采样 %.0fms   kd=%.2f   对象 T=0.10s\n\n",
               dt_demo * 1000.0f, kd_demo);
        printf("   [A] 对误差微分   kd*de/dt     D项峰值 = %10.2f   <-- 打进电流环会烧管\n", pk_err);
        printf("   [B] 微分先行     -kd*dfb/dt   D项峰值 = %10.2f\n", pk_fb);
        if (fabsf(pk_fb) > 0.0001f) {
            printf("\n   => 同一个 kd，[A] 的冲击是 [B] 的 %.0f 倍\n", fabsf(pk_err / pk_fb));
        }
        printf("\n   原因：误差 = 设定值 - 反馈。设定值阶跃那一拍，误差里混进了\n");
        printf("         指令的跳变，再除 dt=1ms，放大成天文数字；反馈只有电机\n");
        printf("         真实运动，物理上转不了那么快，所以微分先行不会炸。\n");
    }

#ifdef _WIN32
    /* VS 里直接运行会闪退，这里停一下让结果留在屏幕上 */
    system("pause");
#endif
    return 0;
}
