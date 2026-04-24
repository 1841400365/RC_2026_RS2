#ifndef RC_2026_RS2_WALKING_GAIT_H
#define RC_2026_RS2_WALKING_GAIT_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 整身对角步态初始化。
 * 作用：
 * 1. 初始化四条腿运行态
 * 2. 建立 (x,z)=(0,0) 对应的参考点
 * 3. 请求 8 台电机进入使能流程
 * 4. 初始化 SBUS 与整身步态状态机
 */
void walking_gait_init(void);

/*
 * 整身对角步态循环函数。
 * 作用：
 * 1. 读取 SBUS 最新通道
 * 2. 根据 CH6 控制步态启停
 * 3. 执行“起步一次 + 对角交替稳态”调度
 * 4. 把四条腿的 nx/nz 映射到位置控制链
 */
void walking_gait_step(void);

#ifdef __cplusplus
}
#endif

#endif /* RC_2026_RS2_WALKING_GAIT_H */
