// [Codex 修改] PC 离线验收。直接执行 Walk、Keep、串联腿正逆解、PD 和力矩限幅。
// 不加入 MCU 编译。仅替换时钟、通信和 IMU，不连接电机。
#include "walk.c"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

Motor_Control motor[MOTOR_COUNT];
volatile uint32_t motor_feedback_tick[MOTOR_COUNT];
int16_t g_sbus_channels[18] = {992, 1792};
Time_Param Time_Points_Param;
uint32_t SystemCoreClock = 480000000U;
uint32_t HAL_GetTick(void) { return (uint32_t)(1000.0f * Time_Points_Param.Now_Tick + 0.5f); }
float GetTick(void)
{
    Time_Points_Param.DWT_tick = HAL_GetTick() * (SystemCoreClock / 1000U);
    return Time_Points_Param.Now_Tick;
}
void Set_All_Motor_Param(const struct Pos_motor *p) { (void)p; }
void motor_torque_fault(uint8_t id, float t) { fprintf(stderr, "motor %d torque %f\n", id, t); abort(); }
void Euler_Update(Euler *e) { (void)e; }
bool motor_all_feedback_ready(void) { return true; }
static bool imu_fresh = true;
bool IMU_IsAttitudeFresh(void) { return imu_fresh; }

static float min_hip = 180, max_hip = -180, min_knee = 180, max_knee = -180;
static float max_speed, max_dx, max_dz, max_dv, max_dff, max_torque;
static float min_margin[4] = {1, 1, 1, 1}, min_load[4] = {100, 100, 100, 100};
static float offsets[4] = {1, 1, 1, 1};
static float corner_margin = 1;
static const float ground = -0.262475f; // 287 mm 减去等分 98.1 N 在 1000 N/m 下的静差
static FILE *trace;

static Kine inverse(int id, foot target)
{
    // 逆解失败时原值保持不变，NaN 哨兵及正解回代能发现不可达目标。
    Param *p = &leg[id].const_param;
    Kine q = {.Pos = {NAN, 0}};
    Kinematic_Inversion(p, &target, &q);
    assert(q.Pos.Alpha >= HIP_MIN_RAD && q.Pos.Alpha <= HIP_MAX_RAD);
    assert(q.Pos.Beta >= KNEE_MIN_RAD && q.Pos.Beta <= KNEE_MAX_RAD);
    foot back;
    Kinematic_Solution(p, &back, &q);
    assert(hypotf(back.p.x - target.p.x, back.p.z - target.p.z) < 1e-6f);
    assert(hypotf(back.v.x - target.v.x, back.v.z - target.v.z) < 1e-5f);
    return q;
}

// 理想平地，下一拍跟随上一拍目标，支撑脚不穿地。只验证几何与指令，不模拟动力学。
static void feedback(void)
{
    for (int i = 0; i < 4; ++i)
    {
        foot f = leg[i].Foot_Target;
        if (f.p.z < ground)
        {
            f.p.z = ground;
            f.v.z = 0;
        }
        Kine q = inverse(i, f), m;
        Joint_Convert_To_Motor(&leg[i].const_param, &q, &m);
        motor[i*2].measure.Pos = m.Pos.Alpha;
        motor[i*2].measure.W = m.Spd.Alpha;
        motor[i*2+1].measure.Pos = m.Pos.Beta;
        motor[i*2+1].measure.W = m.Spd.Beta;
        Get_Now_Pos_Spd(i);
    }
}

// 腿号顺时针排列。直接求质心投影到三条边的有符号垂距，独立于固件分载算法。
static float margin(int swing, float cx, float cy)
{
    float x[3], y[3], result = 1;
    for (int i = 0, j = 0; i < 4; ++i)
    {
        if (i == swing) continue;
        x[j] = leg[i].Foot_Target.p.x + ((i == 0 || i == 3) ? 0.21937f : -0.21937f);
        y[j++] = i < 2 ? -0.163f : 0.163f;
    }
    for (int i = 0; i < 3; ++i)
    {
        int j = (i+1)%3;
        float dx = x[j]-x[i], dy = y[j]-y[i];
        result = fminf(result, (dy*(cx-x[i])-dx*(cy-y[i])) / hypotf(dx, dy));
    }
    return result;
}

// [Codex 修改] 四脚同步前移时，左右换腿所需的前腿合力相同，横向偏心改变两后腿分配。
static void verify_front_loads(void)
{
    const float shift[] = {.030f, .050f, .060f};
    const float expected[] = {6.708f, 11.180f, 13.416f};
    CrawlSupport right, left;
    float saved[4], *rf = right.load_n, *lf = left.load_n;
    for (int i = 0; i < 4; ++i) saved[i] = leg[i].Foot.p.x;
    for (int k = 0; k < 3; ++k)
    {
        for (int i = 0; i < 4; ++i) leg[i].Foot.p.x = stand_x_m + shift[k];
        crawl_loads(Leg_Front_Right, 0, &right);
        crawl_loads(Leg_Front_Left, 0, &left);
        assert(rf[0] == 0 && lf[3] == 0);
        assert(fabsf(rf[3] - lf[0]) < .001f);
        assert(fabsf(rf[1] + rf[2] - 49.05f - expected[k]) < .002f);
        assert(fabsf(lf[1] + lf[2] - 49.05f - expected[k]) < .002f);
        // 同侧只剩一条后腿时，它承担该侧全部静载。用横滚力矩校验左右方向。
        assert(fabsf((lf[2] - rf[1]) * .163f - 98.1f * crawl_com_y_m) < .001f);
        assert(fabsf(rf[1] + lf[2] - 98.1f) < .001f);
    }
    // 不提前移重就抬右后，左前已无减载空间，向右调平必须被截断。
    for (int i = 0; i < 4; ++i) leg[i].Foot.p.x = stand_x_m;
    crawl_loads(Leg_Rear_Right, 2, &right);
    assert(right.diagonal_margin_m < 0 && rf[3] == 0 && right.roll_allowed_n == 0);
    for (int i = 0; i < 4; ++i) leg[i].Foot.p.x = saved[i];
}

static void check_support(int swing)
{
    // 前馈中已有逐腿实测修正，不能再用 W/4 - 前馈反推几何分载。
    const float *load = gait_param.support.load_n;
    assert(gait_param.support.diagonal_margin_m > 0);
    float sum = 0, mx = 0, my = 0;
    for (int i = 0; i < 4; ++i)
    {
        if (i == swing)
        {
            assert(gait_param.feedforward_z[i] == 0);
            continue;
        }
        const float n = load[i];
        assert(leg[i].VMC_Output_Force.z < 0.0f);
        // 单腿承重上限为所在侧总载荷，质心偏移后左右上限不同。
        const float side_y = i < 2 ? -.163f : .163f;
        assert(n > 0 && n <= 49.051f * (1.0f + crawl_com_y_m / side_y));
        min_load[swing] = fminf(min_load[swing], n);
        sum += n;
        mx += n*(side_y - crawl_com_y_m);
        my += n*(leg[i].Foot.p.x + ((i == 0 || i == 3) ? 0.21937f : -0.21937f) - crawl_com_x_m);
    }
    assert(fabsf(sum-98.1f) < 0.001f && fabsf(mx) < 0.001f);
    assert(fabsf(my) < .001f);
    float m = margin(swing, crawl_com_x_m, crawl_com_y_m);
    assert(m > 0);
    min_margin[swing] = fminf(min_margin[swing], m);
    const float delta[4][2] = {{.010f,0},{-.010f,0},{0,.010f},{0,-.010f}};
    for (int j = 0; j < 4; ++j)
        offsets[j] = fminf(offsets[j], margin(swing, crawl_com_x_m+delta[j][0], crawl_com_y_m+delta[j][1]));
    for (int dx = -1; dx <= 1; dx += 2)
        for (int dy = -1; dy <= 1; dy += 2)
            corner_margin = fminf(corner_margin, margin(swing, crawl_com_x_m+dx*.010f, crawl_com_y_m+dy*.010f));
}

static int sample(int ms)
{
    foot prev[4];
    float ff[4];
    for (int i = 0; i < 4; ++i)
    {
        prev[i] = leg[i].Foot_Target;
        ff[i] = gait_param.feedforward_z[i];
    }
    feedback();
    Time_Points_Param.Now_Tick = 9.0f + ms * 0.001f;
    DogFSM();
    int swing = -1;
    for (int i = 0; i < 4; ++i)
    {
        if (gait_param.Leg_State[i] == Swing)
        {
            assert(swing < 0);
            swing = i;
        }
        foot f = leg[i].Foot_Target;
        Kine q = inverse(i, f);
        float hip = q.Pos.Alpha / CHANGE_TO_RADIAN, knee = q.Pos.Beta / CHANGE_TO_RADIAN;
        min_hip = fminf(min_hip, hip);
        max_hip = fmaxf(max_hip, hip);
        min_knee = fminf(min_knee, knee);
        max_knee = fmaxf(max_knee, knee);
        max_speed = fmaxf(max_speed, fmaxf(fabsf(q.Spd.Alpha), fabsf(q.Spd.Beta)));
        max_dx = fmaxf(max_dx, fabsf(f.p.x - prev[i].p.x));
        max_dz = fmaxf(max_dz, fabsf(f.p.z - prev[i].p.z));
        max_dv = fmaxf(max_dv, hypotf(f.v.x-prev[i].v.x, f.v.z-prev[i].v.z));
        // [Codex 修改] 各摆动按实际行程限制每拍位移。前腿水平窗口缩至 240 ms，
        // 120 mm 匀速段每 3 ms 走 2 mm。支撑及换相仍沿用原连续性限制。
        float dx_limit = .0018f, dv_limit = .05f;
        if (i == swing)
        {
            const float dx = fabsf(gait_param.step_length[i]);
            assert(dx <= .15001f);
            const float speed = dx / ((i == 0 || i == 3) ? .180f : .210f);
            dx_limit = speed * .003f + .00001f;
            dv_limit = fmaxf(dv_limit, hypotf(.075f * speed, .028f));
        }
        assert(fabsf(f.p.x - prev[i].p.x) < dx_limit);
        assert(hypotf(f.v.x-prev[i].v.x, f.v.z-prev[i].v.z) < dv_limit);
        max_dff = fmaxf(max_dff, fabsf(ff[i] - gait_param.feedforward_z[i]));
        max_torque = fmaxf(max_torque, fmaxf(fabsf(motor[2*i].target.T), fabsf(motor[2*i+1].target.T)));
        if (trace)
            fprintf(trace,"%d,%d,%d,%.6f,%.6f,%.5f,%.5f,%.3f,%.3f,%.3f\n",
                    ms,i,gait_param.Leg_State[i],f.p.x,f.p.z,f.v.x,f.v.z,gait_param.feedforward_z[i],hip,knee);
    }
    if (swing >= 0) check_support(swing);
    // 仅左后时段允许右前平滑多蹬 11.6 mm，额外速度峰值为 29 mm/s。
    const int right = swing == 1 ? 0 : 1, left = swing == 2 ? 3 : 2;
    for (int i = 0; i < 4; ++i)
        if (i != swing)
        {
            float diff = leg[i].Foot_Target.v.x - leg[i < 2 ? right : left].Foot_Target.v.x;
            if (i == 0 && crawl_order[crawl.slot] == Leg_Rear_Left)
                assert(diff <= 1e-6f && diff >= -.02901f);
            else
                assert(fabsf(diff) < 1e-6f);
        }
    if (crawl.yaw_delta == 0)
        assert(fabsf(leg[right].Foot_Target.v.x - leg[left].Foot_Target.v.x) < 1e-6f);
    return swing;
}

static void begin(void)
{
    ResetDogFSM();
    ChangeDogState(Stand);
    DogFSM();
    SetDogChangeAble(ENABLE);
    ChangeDogState(Keep);
    for (int i = 0; i < 200; ++i)
    {
        DogFSM();
        feedback();
    }
    for (int i = 0; i < 40; ++i)
    {
        assert(!Release_Stand_Trim());
        DogFSM();
        feedback();
    }
    assert(Release_Stand_Trim());
    assert(leg[0].Foot_Target.p.z == -.315f && leg[1].Foot_Target.p.z == -.315f);
    assert(Judge_Keep_State());
    forward_gait = Crawl;
    Set_Walk_Dire(Front);
    ChangeDogState(Walk);
}

// 从真实 Stand 切入 Keep，在平地反馈下检查调平方向、失效退出和起步交接。
static void verify_stand_level(void)
{
    ResetDogFSM();
    ChangeDogState(Stand);
    DogFSM();
    SetDogChangeAble(ENABLE);
    ChangeDogState(Keep);
    const float roll[] = {0.4f, 5.0f, -10.0f, 8.0f, 7.4f};
    const float right_z[] = {-.315f, -.315f, -.307f, -.315f, -.315f};
    const float left_z[] = {-.287f, -.2825f, -.295f, -.287f, -.2801f};
    // 固定平地反馈时，右侧独立加长会增加四腿指令合力。
    const float total_n[] = {154.1f, 145.1f, 154.1f, 154.1f, 140.3f};
    for (int k = 0; k < 5; ++k)
    {
        Euler_Angle.Roll = roll[k];
        imu_fresh = k != 3;
        for (int n = 0; n < 240; ++n)
        {
            DogFSM();
            if (k == 0 && n == 99) assert(fabsf(leg[0].Foot_Target.p.z + .301f) < 1e-6f);
            feedback();
        }
        assert(fabsf(leg[0].Foot_Target.p.z - right_z[k]) < 1e-6f);
        assert(fabsf(leg[1].Foot_Target.p.z - right_z[k]) < 1e-6f);
        assert(fabsf(leg[2].Foot_Target.p.z - left_z[k]) < 1e-6f);
        assert(fabsf(leg[3].Foot_Target.p.z - left_z[k]) < 1e-6f);
        float sum = 0;
        for (int i = 0; i < 4; ++i)
        {
            assert(Action_Param.VMC_Swing_Stand[i].Feedforward_z == 0);
            assert(Action_Param.stand_height[i] == .287f);
            sum += leg[i].VMC_Output_Force.z;
        }
        assert(fabsf(sum + total_n[k]) < .01f);
        if (k == 4)
        {
            // 右倾 7.4° 时右侧到 315 mm 封顶，左侧仍缩短 6.9 mm。
            for (int i = 0; i < 4; ++i)
                assert(fabsf(-leg[i].VMC_Output_Force.z - (i < 2 ? 52.525f : 17.625f)) < .01f);
        }
    }
    imu_fresh = true;
    for (int n = 0; n < 40; ++n)
    {
        assert(!Release_Stand_Trim());
        DogFSM();
        assert(leg[0].Foot_Target.p.z == -.315f);
    }
    assert(Release_Stand_Trim());
    DogFSM(); // 等待到位时保留支撑高度，调平不再渐入
    assert(Release_Stand_Trim() && Judge_Keep_State());
    for (int i = 0; i < 4; ++i)
    {
        assert(Action_Param.VMC_Swing_Stand[i].Feedforward_z == 0);
        assert(leg[i].Foot_Target.p.z == (i < 2 ? -.315f : -.287f));
    }
    Euler_Angle.Roll = 0;
}

// 连续跑一轮，检查各腿独立修正、横滚移重及失效退出。
static void verify_crawl_compensation(void)
{
    begin();
    float previous[4] = {0};
    for (int ms = 0; ms < 2400; ms += 3)
    {
        feedback();
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        // TIM8 每毫秒轮询两台，控制每 3 ms 读取最新回包。
        for (int m = 0; m < 8; ++m)
        {
            const unsigned int phase = (m >= 4 ? 2U : 0U) + (m & 1);
            const uint32_t now = HAL_GetTick();
            const uint32_t tick = now - ((now - phase) % 4U);
            if (tick != motor_feedback_tick[m])
                motor[m].measure.T = motor[m].target.T;
            motor_feedback_tick[m] = tick;
        }
        Euler_Angle.Roll = ms < 600 || ms >= 1200 ? 8.0f : -8.0f;
        imu_fresh = ms < 1800;
        DogFSM();
        for (int i = 0; i < 4; ++i)
        {
            const float ff = gait_param.feedforward_z[i];
            if (i != crawl_order[crawl.slot])
                assert(fabsf(leg[i].Foot_Target.p.z - (i < 2 ? -.315f : -.287f)) < 1e-6f);
            assert(fabsf(ff - previous[i]) < 1.1f);
            previous[i] = ff;
            if (gait_param.Leg_State[i] == Swing)
                assert(ff == 0);
            else if (ms % 600 > 120 && ms % 600 < 480)
                assert(leg[i].VMC_Output_Force.z < 0);
        }
        if (ms % 600 != 450) continue;
        const float expected = (float[]){3, -3, 3, 0}[ms / 600];
        assert(fabsf(crawl.roll_n - expected) < .01f);
        CrawlSupport base;
        float *load = gait_param.support.load_n, *nominal = base.load_n, pitch = 0;
        const int swing = crawl_order[crawl.slot];
        crawl_loads(swing, 0, &base);
        assert(HAL_GetTick() - crawl.trim_ms <= 6U);
        for (int i = 0; i < 4; ++i)
        {
            assert(load[i] >= -1e-5f);
            pitch += (load[i] - nominal[i]) * (leg[i].Foot.p.x + ((i == 0 || i == 3) ? .21937f : -.21937f));
        }
        assert(load[swing] == 0 && fabsf(pitch) < .001f);
        assert(fabsf(load[0] + load[1] + load[2] + load[3] - 98.1f) < .001f);
        const float shift = load[0] + load[1] - nominal[0] - nominal[1];
        assert(fabsf(shift) <= fabsf(expected) + .01f);
        assert(fabsf(shift - gait_param.support.roll_allowed_n) < .001f);
        // 齐脚起步若没达到 3 N，必须是左前已无减载余量。
        if (swing == Leg_Rear_Right)
            assert(shift > 1.99f && (shift > 2.99f || fabsf(load[Leg_Front_Left]) < .001f));
        if (swing == Leg_Front_Right) assert(shift < -2.99f);
        if (swing == Leg_Rear_Left) assert(shift > 2.99f);
    }
    imu_fresh = true;
    Euler_Angle.Roll = 2.0f;
    for (int ms = 2400; ms < 3000; ms += 3)
    {
        feedback();
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        DogFSM();
    }
    assert(fabsf(gait_param.support.roll_request_n - 1.35f) < .01f);
    Euler_Angle.Roll = 0;
    // 三脚误差为 -20、+10、+5 N，最大修正受限后仍应同比缩放。
    const float load[] = {24.525f, 24.525f, 24.525f, 0};
    const float measured[] = {4.525f, 34.525f, 29.525f};
    Time_Points_Param.Now_Tick = 12.0f;
    for (int i = 0; i < 3; ++i)
    {
        Point f = {0, 0, -measured[i]};
        Order torque;
        VMC_Jacobi_Matrix(&leg[i], &leg[i].const_param, &f, &torque);
        motor[2*i].measure.T = torque.Alpha;
        motor[2*i + 1].measure.T = torque.Beta;
        motor_feedback_tick[2*i] = 11999;
        motor_feedback_tick[2*i+1] = 12000;
        crawl.trim_n[i] = 0;
    }
    motor_feedback_tick[5] = 11996; // 一条腿只有新髋，三条腿都应等待
    crawl_update_trim(Leg_Front_Left, load);
    assert(crawl.trim_n[0] == 0 && crawl.trim_n[1] == 0 && crawl.trim_n[2] == 0);
    motor_feedback_tick[5] = 12000;
    crawl_update_trim(Leg_Front_Left, load);
    assert(fabsf(crawl.trim_n[0] + .30f) < .001f);
    assert(fabsf(crawl.trim_n[1] - .15f) < .001f);
    assert(fabsf(crawl.trim_n[2] - .075f) < .001f);
    assert(crawl_support_ff(0, load[0], 1, 0, &walk_stance_pd) < 0);
    assert(crawl_support_ff(1, load[1], 1, 0, &walk_stance_pd) > 0);
    const float prev = crawl.trim_n[0];
    Time_Points_Param.Now_Tick += .003f;
    crawl_update_trim(Leg_Front_Left, load);
    assert(crawl.trim_n[0] == prev);
    Time_Points_Param.Now_Tick += .006f;
    crawl_update_trim(Leg_Front_Left, load);
    assert(crawl.trim_n[0] > prev && crawl.trim_n[0] < 0);
    // 复现右前摆动时左后位置弹力仅约 24 N、理论载荷接近 0 的情形。
    LEG *lr = &leg[Leg_Rear_Left];
    lr->Foot.p.z = -.26525f;
    lr->Foot.v.z = 0;
    lr->Foot_Target.p.z = -.287f;
    lr->Foot_Target.v.z = 0;
    PD support = walk_stance_pd;
    support.Feedforward_z = crawl_support_ff(Leg_Rear_Left, 0, 1, 19.0f, &support);
    Apply_Foot_Target_Force(lr, &support);
    assert(fabsf(lr->VMC_Output_Force.z + 5.0f) < .001f);
    for (int m = 0; m < 8; ++m) motor[m].measure.T = 0;
}

static void verify_walk(void)
{
    begin();
    int count[4] = {0};
    const int expected[] = {1,0,2,3};
    for (int ms = 0; ms < 7200; ms += 3)
    {
        int id = sample(ms), t = ms%600;
        assert(crawl_active && fabsf(gait_param.term - 2.4f) < 1e-6f);
        if (t > 120 && t < 480) assert(id == expected[ms/600%4]);
        if (t < 120 || t > 480) assert(id == -1);
        if (id >= 0) ++count[id];
        if (t == 300)
        {
            const float expected_lift = id == Leg_Front_Right ? .040f : .035f;
            assert(fabsf(leg[id].Foot_Target.p.z - ground - expected_lift) < 1e-6f);
        }
        if (ms == 900) assert(fabsf(gait_param.step_length[0] - .0791f) < 1e-6f);
        if (ms >= 2400 && t == 300)
            assert(fabsf(gait_param.step_length[id] - (id == 0 ? .1316f : .120f)) < 1e-6f);
        if (ms % 2400 == 1050) assert(fabsf(leg[0].Foot_Target.p.x - crawl.shift_x - .0066f) < 1e-6f);
        if (ms % 2400 == 1200) assert(fabsf(leg[0].Foot_Target.p.x + .0084f) < 1e-6f);
        if (ms == 900) forward_gait = Trot; // 行走途中改变选择不能切步态
    }
    for (int i = 0; i < 4; ++i) assert(abs(count[i] - 360) <= 3);
}

// [Codex 修改] 跨 ±180° 保持起步朝向，CH1 偏转不得改变 Crawl，检查后蹬及实际落点。
static void verify_crawl_yaw(void)
{
    Euler_Angle.Yaw = -179.0f;
    g_sbus_channels[0] = 192;
    begin();
    for (int ms = 0; ms <= 14400; ms += 3)
    {
        if (ms == 300) Euler_Angle.Yaw = 178.0f;
        if (ms == 3900) Euler_Angle.Yaw = 160.0f;
        if (ms == 6900) Euler_Angle.Yaw = -150.0f;
        if (ms == 12300) imu_fresh = false;
        int id = sample(ms);
        // [Codex 修改] 日志记录当前步的实际差动，排脚、IMU 失效后的新步均为零。
        assert(gait_param.yaw_correction_m == crawl.yaw_delta);
        if (ms == 900) assert(gait_param.yaw_reference_ready && gait_param.yaw_correction_m == 0);
        if (ms == 300) assert(Euler_Angle.Target_Yaw == -179.0f);
        if (ms == 1500)
        {
            assert(fabsf(crawl.yaw_delta - .012f) < 1e-6f);
            assert(leg[0].Foot_Target.v.x < leg[3].Foot_Target.v.x);
        }
        if (ms == 4500) assert(crawl.yaw_delta == .030f);
        if (ms == 7500) assert(crawl.yaw_delta == 0);
        if (ms == 8100) assert(crawl.yaw_delta == -.020f);
        if (ms == 8700) assert(crawl.yaw_delta == -.030f);
        if (ms == 12900) assert(crawl.yaw_delta == 0);
        if (ms == 3900 || ms == 6900 || ms == 12300)
        {
            // 分别为左后、左前、右后。纠偏稳定满一轮后检查实际规划行程。
            const float expected = ms == 3900 ? .108f : .090f;
            assert(id == (ms == 3900 ? 2 : (ms == 6900 ? 3 : 1)));
            assert(fabsf(gait_param.step_length[id] - expected) < 1e-6f);
        }
    }
    imu_fresh = true;
    Euler_Angle.Yaw = 0;
    g_sbus_channels[0] = 992;
}

// 跨过累计秒数 128、256 s 的精度变化点和多次 DWT 回绕，固定种子切换纠偏极值。
static void verify_long_crawl(void)
{
    begin();
    uint32_t state = 1;
    for (int ms = 0; ms < 512 * 600; ms += 3)
    {
        if (ms % 600 == 300)
        {
            state = 1664525U * state + 1013904223U;
            Euler_Angle.Yaw = (state >> 31) ? 9.0f : -9.0f;
        }
        sample(ms);
        assert(crawl.slot == ms / 600 % 4);
    }
    Euler_Angle.Yaw = 0;
}

// [Codex 修改] 用实际雅可比生成两只前脚的反馈力矩，短脉冲和单独的位置偏差都不应触发。
static void verify_front_contact(void)
{
    begin();
    for (int ms = 0; ms <= 2400; ms += 3)
    {
        int t = ms % 600;
        if (ms / 600 % 2 == 0 || t < 375 || t > 480)
        {
            sample(ms);
            continue;
        }
        const int id = ms < 1200 ? 0 : 3;
        feedback();
        foot blocked = leg[id].Foot;
        blocked.p.z = ground + .040f;
        leg[id].Joint = inverse(id, blocked);
        leg[id].Foot = blocked;
        // 注入 12 ms 的脉冲，中断后再连续加载。
        Point load = {0, 0, (t < 387 || t >= 402) ? -15.0f : 0.0f};
        Order torque;
        VMC_Jacobi_Matrix(&leg[id], &leg[id].const_param, &load, &torque);
        motor[2*id].measure.T = torque.Alpha;
        motor[2*id+1].measure.T = torque.Beta;
        const float z = leg[id].Foot_Target.p.z;
        crawl_targets(&gait_param, t * .001f);
        assert(gait_param.feedforward_z[id] == 0);
        if (t >= 402) assert(fabsf(leg[id].Foot_Target.v.x) < 1e-6f);
        if (t <= 420) assert(crawl.blocked_height == 0);
        // [Codex 修改] 同一时刻确认受阻，右前 40 mm 轨迹剩余的下降距离更大。
        if (t >= 423)
        {
            const float expected_h = id == Leg_Front_Right ? .0109f : .0095f;
            assert(fabsf(crawl.blocked_height - expected_h) < .0005f);
        }
        if (t == 480)
        {
            assert(fabsf(leg[id].Foot_Target.p.z - ground - .5f * crawl.blocked_height) < 1e-6f);
            assert(fabsf(leg[id].Foot_Target.p.z - z) < .00001f);
            assert(fabsf(leg[id].Foot_Target.v.z) < .00001f);
            motor[2*id].measure.T = motor[2*id+1].measure.T = 0;
        }
    }
}

static void verify_restart(void)
{
    begin();
    for (int ms = 0; ms <= 1800; ms += 3)
    {
        if (ms == 300) gait_param.Walk_State = WalkCenterRequested;
        if (ms == 750)
        {
            assert(GetNowDogState() == Keep && Judge_Keep_State());
            ChangeDogState(Walk);
        }
        if (ms == 1290) gait_param.Walk_State = WalkCenterPending;
        if (ms == 1410) gait_param.Walk_State = Later;
        if (ms == 1650) Request_Walk_Stop();
        int id = sample(ms);
        if (ms == 1050) assert(id == 0);
        if (ms >= 1350 && ms < 1410) assert(id == -1);
        if (ms == 1710) assert(id == 2);
    }
    for (int ms = 1803; ms <= 2040; ms += 3) sample(ms);
    assert(GetNowDogState() == Keep && Judge_Keep_State());
}

// 从原有 Trot 两个方向和转向极值停下，保持原脚位，随后选择 Crawl。
static void verify_trot_entry(dire_state direction, int ch1)
{
    begin();
    Set_Walk_Dire(direction);
    forward_gait = direction == Front ? Trot : Crawl;
    g_sbus_channels[0] = ch1;
    for (int ms = 0; ms <= 1230; ms += 3)
    {
        feedback();
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        if (ms == 900) gait_param.Walk_State = WalkCenterRequested;
        DogFSM();
        assert(!crawl_active && gait_param.term == 1.20f);
        if (ms == 300)
            assert(fabsf(gait_param.step_length[0] - gait_param.step_length[3] -
                         2.0f * gait_param.yaw_correction_m) < 1e-6f);
        if (ms == 300) assert(gait_param.Leg_State[0] == Swing && gait_param.Leg_State[2] == Swing);
    }
    assert(GetNowDogState() == Keep && Judge_Keep_State());
    forward_gait = Crawl;
    g_sbus_channels[0] = 992;
    Set_Walk_Dire(Front);
    ChangeDogState(Walk);
    for (int ms = 1233; ms < 6100; ms += 3)
    {
        sample(ms);
        assert(crawl_active);
    }
}

static void verify_squat(void)
{
    ResetDogFSM();
    squat_enter();
    SetDogChangeAble(ENABLE);
    ChangeDogState(Keep);
    DogFSM();
    forward_gait = Crawl;
    Set_Walk_Dire(Front);
    ChangeDogState(Walk);
    DogFSM();
    Time_Points_Param.Now_Tick += .300f;
    DogFSM();
    assert(!crawl_active && gait_param.term == 1.10f);
    assert(gait_param.Leg_State[0] == Swing && gait_param.Leg_State[2] == Swing);
}

int main(void)
{
    setbuf(stdout, NULL);
    leg_init();
    verify_stand_level();
    verify_front_loads();
    verify_crawl_compensation();
    puts("PASS: stand leveling, crawl load and roll compensation");
    trace = fopen("build/crawl_trace.csv","w");
    assert(trace);
    fprintf(trace,"ms,leg,swing,x_m,z_m,vx,vz,ff_n,hip_deg,knee_deg\n");
    verify_walk();
    fclose(trace);
    trace = NULL;
    verify_crawl_yaw();
    verify_long_crawl();
    verify_front_contact();
    verify_restart();
    for (int ch1 = 192; ch1 <= 1792; ch1 += 800)
    {
        verify_trot_entry(Front, ch1);
        verify_trot_entry(Back, ch1);
    }
    verify_squat();
    printf("min margin mm per leg %.3f %.3f %.3f %.3f\n",min_margin[0]*1000,min_margin[1]*1000,min_margin[2]*1000,min_margin[3]*1000);
    printf("min support N per swing %.3f %.3f %.3f %.3f\n",min_load[0],min_load[1],min_load[2],min_load[3]);
    printf("min margin with +/-10mm X, +/-10mm Y: %.3f %.3f %.3f %.3f mm\n",1000*offsets[0],1000*offsets[1],1000*offsets[2],1000*offsets[3]);
    printf("worst combined X and Y offsets of 10mm: %.3f mm\n",1000*corner_margin);
    printf("hip %.3f..%.3f knee %.3f..%.3f peak rad/s %.3f torque Nm %.3f\n",min_hip,max_hip,min_knee,max_knee,max_speed,max_torque);
    printf("max 3ms dx dz mm %.3f %.3f dv %.3f m/s dff %.3f N\n",max_dx*1000,max_dz*1000,max_dv,max_dff);
    assert(max_dz < .0014f && max_dff < 1.1f);
    assert(max_torque < 23.0f && max_speed < 30.0f);
    puts("PASS");
    return 0;
}
