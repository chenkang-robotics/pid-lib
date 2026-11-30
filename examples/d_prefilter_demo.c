/**
 * @file    d_prefilter_demo.c
 * @brief   微分先行对比实验 —— 同一个阶跃，两种 D 项写法差多少倍
 *
 * 场景：云台收到指令，目标角度从 0 突变到 1.0（阶跃）
 *       采样周期 1ms，kd = 0.5，对象为带惯量的一阶系统
 *
 * 对比：
 *   [A] 传统：D = kd * de/dt      （对误差微分）
 *   [B] 先行：D = -kd * dfb/dt    （对反馈微分）
 *
 * 编译：build.bat 或 cl /utf-8 d_prefilter_demo.c
 */

#include <stdio.h>
#include <math.h>
#include <windows.h>

#define DT          0.001f      /* 采样周期 1ms */
#define N           3000        /* 仿真 3 秒 */
#define STEP_T      0.2f        /* 0.2 秒时设定值突变 */
#define OBJ_T       0.10f       /* 对象时间常数 0.1s */
#define KD_TEST     0.50f       /* 微分增益 */

int main(void)
{
    SetConsoleOutputCP(CP_UTF8);

    float sp = 0.0f;            /* 设定值 */
    float fb = 0.0f;            /* 反馈（实际角度） */
    float fb_prev = 0.0f;
    float e_prev = 0.0f;

    float peak_err = 0.0f;      /* [A] 对误差微分的峰值 */
    float peak_fb  = 0.0f;      /* [B] 对反馈微分的峰值 */

    int k;
    int step_k = -1;            /* 阶跃发生的那一拍 */

    for (k = 0; k < N; k++) {
        float t = k * DT;
        float e, dA, dB;

        /* 0.2 秒时，指令突变 0 -> 1.0 */
        if (t >= STEP_T && sp == 0.0f) {
            sp = 1.0f;
            step_k = k;
        }

        e = sp - fb;

        /* [A] 传统做法：对误差微分 */
        dA = KD_TEST * (e - e_prev) / DT;

        /* [B] 微分先行：对反馈微分 */
        dB = -KD_TEST * (fb - fb_prev) / DT;

        if (fabsf(dA) > fabsf(peak_err)) {
            peak_err = dA;
        }
        if (fabsf(dB) > fabsf(peak_fb)) {
            peak_fb = dB;
        }

        e_prev  = e;
        fb_prev = fb;

        /* 对象响应：一阶惯性，输出平滑跟随（物理上不可能瞬移） */
        fb += (sp - fb) * DT / OBJ_T;
    }

    printf("\n");
    printf("========================================================================\n");
    printf("  微分先行对比实验：设定值阶跃时，D 项到底会炸多大\n");
    printf("========================================================================\n\n");

    printf("  场景：目标角度 0 -> 1.0 突变（发生在 t = %.2fs 那一拍）\n", STEP_T);
    printf("  采样 dt = %.0fms    kd = %.2f    对象时间常数 T = %.2fs\n\n",
           DT * 1000.0f, KD_TEST, OBJ_T);

    printf("  ----------------------------------------------------------------------\n");
    printf("  [A] 传统做法  D = kd * de/dt   （对误差微分）\n");
    printf("  ----------------------------------------------------------------------\n");
    printf("      D 项峰值 = %10.4f\n", peak_err);
    printf("      △ 误差在那一拍从 0 跳到 1.0，除以 1ms -> 瞬间算出天文数字\n\n");

    printf("  ----------------------------------------------------------------------\n");
    printf("  [B] 微分先行  D = -kd * dfb/dt （对反馈微分）\n");
    printf("  ----------------------------------------------------------------------\n");
    printf("      D 项峰值 = %10.4f\n", peak_fb);
    printf("      △ 反馈是电机真实转到的位置，只能平滑变化，D 项平缓\n\n");

    printf("  ----------------------------------------------------------------------\n");
    if (fabsf(peak_fb) > 0.0001f) {
        printf("  结论：同样一个 kd，[A] 的冲击是 [B] 的 %.0f 倍\n",
               fabsf(peak_err / peak_fb));
    }
    printf("        这就是工程上不用 de/dt、而用 -dfb/dt 的全部理由\n");
    printf("  ----------------------------------------------------------------------\n\n");

    printf("  再想一层：如果这个 D 项直接送进电机电流环，\n");
    printf("  [A] 那一拍等于让电机瞬间吃 %.0f 倍额定电流 —— 不是抖一下，是烧管。\n\n", fabsf(peak_err));

    printf("  改 kd 再跑一次，看两个峰值怎么变（kd 在源码第 24 行 KD_TEST）。\n\n");

    printf("  按回车键退出...\n");
    (void)getchar();
    return 0;
}
