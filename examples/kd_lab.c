/**
 * @file    kd_lab.c
 * @brief   微分先行实验台 —— 运行时输入 kd，立刻看到两种 D 项的冲击差多少
 *
 * 用法：双击桌面「微分先行实验台」，按提示输入 kd（比如 0.5、2、10）
 *
 * 目的：亲手验证一个结论 —— 无论 kd 取多少，
 *       "对误差微分" 的冲击永远是 "对反馈微分" 的固定倍数。
 *       所以这个冲击不能靠调参数解决，只能靠改算法结构（换成微分先行）。
 */

#include <stdio.h>
#include <math.h>
#include <windows.h>

#define DT      0.001f      /* 采样 1ms */
#define STEP_T  0.20f       /* 0.2s 时设定值 0 -> 1.0 突变 */
#define OBJ_T   0.10f       /* 对象时间常数 0.1s */

static void run_once(float kd, float *pk_err, float *pk_fb)
{
    float sp = 0.0f, fb = 0.0f, fb_pv = 0.0f, e_pv = 0.0f;
    float me = 0.0f, mf = 0.0f;
    int k;

    for (k = 0; k < 3000; k++) {
        float t = (float)k * DT;
        float e, d_err, d_fb;

        if (t >= STEP_T) {
            sp = 1.0f;
        }

        e = sp - fb;

        d_err = kd * (e - e_pv) / DT;           /* [A] 对误差微分 */
        d_fb  = -kd * (fb - fb_pv) / DT;        /* [B] 微分先行 */

        if (fabsf(d_err) > fabsf(me)) {
            me = d_err;
        }
        if (fabsf(d_fb) > fabsf(mf)) {
            mf = d_fb;
        }

        e_pv  = e;
        fb_pv = fb;
        fb += (sp - fb) * DT / OBJ_T;
    }

    *pk_err = me;
    *pk_fb  = mf;
}

int main(void)
{
    char buf[64];

    SetConsoleOutputCP(CP_UTF8);

    printf("\n");
    printf("====================================================================\n");
    printf("  微分先行实验台\n");
    printf("====================================================================\n");
    printf("  场景：云台目标角度 0 突然变到 1.0（指令阶跃）\n");
    printf("        采样 1ms，对象时间常数 0.1s\n\n");
    printf("  两种 D 项写法，看看冲击差多少倍：\n");
    printf("    [A] 对误差微分   D = kd * de/dt     （教科书写法）\n");
    printf("    [B] 微分先行     D = -kd * dfb/dt   （工程做法）\n");
    printf("\n");
    printf("--------------------------------------------------------------------\n");

    for (;;) {
        float kd = 0.50f;
        float pk_err = 0.0f, pk_fb = 0.0f;

        printf("\n请输入 kd（直接回车 = 0.50，输入 q 退出）：");

        if (fgets(buf, sizeof(buf), stdin) == NULL) {
            break;
        }
        if (buf[0] == 'q' || buf[0] == 'Q') {
            break;
        }
        if (buf[0] != '\n' && buf[0] != '\r') {
            if (sscanf(buf, "%f", &kd) != 1) {
                printf("  输入看不懂，按 0.50 算。\n");
                kd = 0.50f;
            }
        }
        if (kd < 0.0001f) {
            kd = 0.0001f;
        }

        run_once(kd, &pk_err, &pk_fb);

        printf("\n  kd = %.2f\n", kd);
        printf("  ----------------------------------------------------------------\n");
        printf("   [A] 对误差微分   D 峰值 = %12.2f   <-- 打进电流环会烧管\n", pk_err);
        printf("   [B] 微分先行     D 峰值 = %12.2f\n", pk_fb);
        if (fabsf(pk_fb) > 0.0001f) {
            printf("   => [A] 是 [B] 的 %.1f 倍\n", fabsf(pk_err / pk_fb));
        }
        printf("  ----------------------------------------------------------------\n");
        printf("  注意看：换个 kd 再试，这个倍数会变吗？\n");
    }

    printf("\n再见。\n\n");
    return 0;
}
