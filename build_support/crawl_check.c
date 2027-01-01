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
static bool forward_requested = true;
static unsigned command_reads;
bool Crawl_Direction_Requested(bool backward)
{
    assert(backward == (gait_param.Dire == Back));
    ++command_reads;
    return forward_requested;
}

static float min_hip = 180, max_hip = -180, min_knee = 180, max_knee = -180;
static float max_speed, max_dx, max_dz, max_dv, max_dff, max_torque;
static float min_margin[4] = {1, 1, 1, 1}, min_load[4] = {100, 100, 100, 100};
static float offsets[4] = {1, 1, 1, 1};
static float corner_margin = 1;
static const float ground = -0.263975f; // 平地静站：平均目标 288.5 mm 减去 24.525 mm 静差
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

static void feedback_leg(int i, foot f)
{
    Kine q = inverse(i, f), m;
    Joint_Convert_To_Motor(&leg[i].const_param, &q, &m);
    motor[i*2].measure.Pos = m.Pos.Alpha;
    motor[i*2].measure.W = m.Spd.Alpha;
    motor[i*2+1].measure.Pos = m.Pos.Beta;
    motor[i*2+1].measure.W = m.Spd.Beta;
    Get_Now_Pos_Spd(i);
}

// 按给定竖直反力生成电机反馈，收步验收仍走固件的力矩反算和时间配对。
static void feedback_load(int i, float load)
{
    Point force = {0, 0, -load};
    Order torque;
    VMC_Jacobi_Matrix(&leg[i], &leg[i].const_param, &force, &torque);
    motor[2*i].measure.T = torque.Alpha;
    motor[2*i + 1].measure.T = torque.Beta;
    motor_feedback_tick[2*i] = HAL_GetTick() - 1;
    motor_feedback_tick[2*i + 1] = HAL_GetTick();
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
        feedback_leg(i, f);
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
        // 测试力臂以质心为基准，独立于站立脚位。
        for (int i = 0; i < 4; ++i) leg[i].Foot.p.x = body.com_x_m + shift[k];
        crawl_loads(Leg_Front_Right, 0, &right);
        crawl_loads(Leg_Front_Left, 0, &left);
        assert(rf[0] == 0 && lf[3] == 0);
        assert(fabsf(rf[3] - lf[0]) < .001f);
        assert(fabsf(rf[1] + rf[2] - 49.05f - expected[k]) < .002f);
        assert(fabsf(lf[1] + lf[2] - 49.05f - expected[k]) < .002f);
        // 同侧只剩一条后腿时，它承担该侧全部静载。用横滚力矩校验左右方向。
        assert(fabsf((lf[2] - rf[1]) * .163f - 98.1f * body.com_y_m) < .001f);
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
        assert(n > 0 && n <= 49.051f * (1.0f + body.com_y_m / side_y));
        min_load[swing] = fminf(min_load[swing], n);
        sum += n;
        mx += n*(side_y - body.com_y_m);
        my += n*(leg[i].Foot.p.x + ((i == 0 || i == 3) ? 0.21937f : -0.21937f) - body.com_x_m);
    }
    assert(fabsf(sum-98.1f) < 0.001f && fabsf(mx) < 0.001f);
    assert(fabsf(my) < .001f);
    float m = margin(swing, body.com_x_m, body.com_y_m);
    assert(m > 0);
    min_margin[swing] = fminf(min_margin[swing], m);
    const float delta[4][2] = {{.010f,0},{-.010f,0},{0,.010f},{0,-.010f}};
    for (int j = 0; j < 4; ++j)
        offsets[j] = fminf(offsets[j], margin(swing, body.com_x_m+delta[j][0], body.com_y_m+delta[j][1]));
    for (int dx = -1; dx <= 1; dx += 2)
        for (int dy = -1; dy <= 1; dy += 2)
            corner_margin = fminf(corner_margin, margin(swing, body.com_x_m+dx*.010f, body.com_y_m+dy*.010f));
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
    // 仅左后时段允许右前平滑多蹬，21.6 mm 在 600 ms 内收回。
    const int right = swing == 1 ? 0 : 1, left = swing == 2 ? 3 : 2;
    for (int i = 0; i < 4; ++i)
        if (i != swing)
        {
            float diff = leg[i].Foot_Target.v.x - leg[i < 2 ? right : left].Foot_Target.v.x;
            if (i == 0 && crawl.order[crawl.slot] == Leg_Rear_Left)
                assert(diff <= 1e-6f && diff >= -1.5f * crawl.rf_extra / step_slot_s - 1e-5f);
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
    assert(leg[0].Foot_Target.p.z == -.290f && leg[1].Foot_Target.p.z == -.290f);
    assert(Judge_Keep_State());
    forward_gait = Crawl;
    Set_Walk_Dire(Front);
    ChangeDogState(Walk);
}

// 从真实 Stand 切入 Keep，在平地反馈下检查调平方向、失效退出和起步交接。
static void verify_stand_level(void)
{
    ResetDogFSM();
    for (int i = 0; i < 4; ++i)
        leg[i].Foot_Target = (foot){.p = {stand_x_m, 0, -.200f}};
    feedback();
    ChangeDogState(Stand);
    // 走完实际起立轨迹和到位检查，确认切入 Keep 时没有第二段加高。
    for (int ms = 0; ms <= 4251; ms += 3)
    {
        Time_Points_Param.Now_Tick = ms * .001f;
        DogFSM();
        if (ms >= 4000)
            for (int i = 0; i < 4; ++i)
                assert(fabsf(leg[i].Foot_Target.p.z - Upright_Support_Z(i)) < 1e-6f);
        feedback();
    }
    assert(GetNowDogState() == Keep && !posture_timed_out && Judge_Keep_State());
    const float roll[] = {0.4f, 5.0f, -10.0f, 8.0f, 7.4f};
    const float right_z[] = {-.290f, -.290f, -.282f, -.290f, -.290f};
    const float left_z[] = {-.287f, -.2825f, -.295f, -.287f, -.2801f};
    // 右侧 290 mm、左侧 287 mm，右倾时只缩短左腿。
    const float total_n[] = {98.1f, 89.1f, 98.1f, 98.1f, 84.3f};
    for (int k = 0; k < 5; ++k)
    {
        Euler_Angle.Roll = roll[k];
        imu_fresh = k != 3;
        for (int n = 0; n < 240; ++n)
        {
            DogFSM();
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
            assert(Action_Param.stand_height[i] == (i < 2 ? .290f : .287f));
            sum += leg[i].VMC_Output_Force.z;
        }
        assert(fabsf(sum + total_n[k]) < .01f);
        if (k == 4)
        {
            // 右倾 7.4° 时右侧到 290 mm 封顶，左侧仍缩短 6.9 mm。
            for (int i = 0; i < 4; ++i)
                assert(fabsf(-leg[i].VMC_Output_Force.z - (i < 2 ? 26.025f : 16.125f)) < .01f);
        }
    }
    imu_fresh = true;
    for (int n = 0; n < 40; ++n)
    {
        assert(!Release_Stand_Trim());
        DogFSM();
        assert(leg[0].Foot_Target.p.z == -.290f);
    }
    assert(Release_Stand_Trim());
    DogFSM(); // 等待到位时保留支撑高度，调平不再渐入
    assert(Release_Stand_Trim() && Judge_Keep_State());
    for (int i = 0; i < 4; ++i)
    {
        assert(Action_Param.VMC_Swing_Stand[i].Feedforward_z == 0);
        assert(leg[i].Foot_Target.p.z == Upright_Support_Z(i));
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
        Euler_Angle.Roll = ms < 1800 ? 8.0f : -8.0f;
        imu_fresh = ms < 600 || ms >= 1200;
        DogFSM();
        for (int i = 0; i < 4; ++i)
        {
            const float ff = gait_param.feedforward_z[i];
            if (i != crawl.order[crawl.slot])
                assert(fabsf(leg[i].Foot_Target.p.z - Upright_Support_Z(i)) < 1e-6f);
            assert(fabsf(ff - previous[i]) < 1.1f);
            previous[i] = ff;
            if (gait_param.Leg_State[i] == Swing)
                assert(ff == 0);
            else if (ms % 600 > 120 && ms % 600 < 480)
                assert(leg[i].VMC_Output_Force.z < 0);
        }
        if (ms % 600 != 450) continue;
        const float expected = (float[]){2, 0, 2, -2}[ms / 600];
        assert(fabsf(crawl.roll_n - expected) < .01f);
        CrawlSupport base;
        float *load = gait_param.support.load_n, *nominal = base.load_n, pitch = 0;
        const int swing = crawl.order[crawl.slot];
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
        // 这四个采样点的支撑余量足以完成请求的左右移重。
        assert(fabsf(shift - expected) < .01f);
        assert(fabsf(shift - gait_param.support.roll_allowed_n) < .001f);
    }
    imu_fresh = true;
    Euler_Angle.Roll = 2.0f;
    for (int ms = 2400; ms < 3000; ms += 3)
    {
        feedback();
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        DogFSM();
    }
    assert(fabsf(gait_param.support.roll_request_n - .75f) < .01f);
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

// 前进及后退均在首轮结束后改时序。每段的摆动仍占 360 ms。
static int expected_lift_ms(int ms)
{
    if (ms < 2400) return 120;
    return ms % 1200 < 600 ? 135 : 105;
}

// 真实状态机直行三轮，分开检查首轮、过渡和稳态。四脚同向换载时，跨段速度不归零，边界脚位保持原规划。
static void verify_crawl_join(void)
{
    begin();
    float peak_v = 0.0f, peak_a = 0.0f;
    float slow = 1, fast = 0, accel = 0, clearance = 1, ahead = 0, behind = 0;
    for (int ms = 0; ms <= 7200; ms += 3)
    {
        const int t = ms % 600;
        const int lift = expected_lift_ms(ms), land = lift + 360;
        const bool join = ms > 0 && t == 0;
        foot prev[4];
        float end_x[4];
        for (int i = 0; i < 4; ++i)
        {
            prev[i] = leg[i].Foot_Target;
            end_x[i] = crawl.end_x[i];
        }
        feedback();
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        DogFSM();
        if (ms == 0) assert(leg[1].Foot_Target.v.x == 0.0f);
        if (ms >= 2400)
        {
            // 从始终着地的左侧脚读公共速度，排除右前额外后蹬。
            const int id = crawl.order[crawl.slot];
            const int ref = id == Leg_Rear_Left ? Leg_Front_Left : Leg_Rear_Left;
            const foot f = leg[ref].Foot_Target;
            const float error = crawl.start_x[ref] - f.p.x - t * .001f * .05625f;
            ahead = fmaxf(ahead, error);
            behind = fminf(behind, error);
            // 2400 ms 处承接首轮出口速度，过渡期间仍执行原限值。
            assert(-f.v.x > .014f && -f.v.x < .170f);
            assert(fabsf(f.v.x - prev[ref].v.x) / .003f < 1.35f);
            if (ms >= 4800)
            {
                slow = fminf(slow, -f.v.x);
                fast = fmaxf(fast, -f.v.x);
                accel = fmaxf(accel, fabsf(f.v.x - prev[ref].v.x) / .003f);
            }
            if (t >= lift && t <= land)
                clearance = fminf(clearance, margin(id, body.com_x_m, body.com_y_m));
            if (t == lift || t == land)
                assert(fabsf(leg[id].Foot_Target.v.x + .05625f) < 1e-5f);
            // 起摆和触地附近，摆动脚与着地脚的相对位置应保持不变。
            if ((t >= lift && t <= lift + 24) || (t >= land - 33 && t <= land))
                assert(fabsf(leg[id].Foot_Target.v.x - f.v.x) < 1e-5f);
            if (t == 0) assert(fabsf(crawl.start_x[ref] - crawl.end_x[ref] - .03375f) < 1e-6f);
            assert(fabsf(f.p.x - prev[ref].p.x - .0015f * (f.v.x + prev[ref].v.x)) < 1e-5f);
        }
        for (int i = 0; i < 4; ++i)
        {
            const foot f = leg[i].Foot_Target;
            if (join)
            {
                assert(fabsf(f.p.x - end_x[i]) < 1e-6f);
                assert(fabsf(f.v.x - prev[i].v.x) < .03f);
                assert(f.v.x < -.01f);
            }
            // 理想直行中，支撑脚不应向前推着机身倒退。
            if (gait_param.Leg_State[i] == Stance) assert(f.v.x <= 1e-6f);
            if (ms > 0 && (t >= land + 3 || t <= lift))
            {
                // 位置增量应与两拍速度的梯形积分一致，防止仅改速度指令。
                assert(fabsf(f.p.x - prev[i].p.x - .0015f * (f.v.x + prev[i].v.x)) < .00001f);
                peak_v = fmaxf(peak_v, fabsf(f.v.x));
                peak_a = fmaxf(peak_a, fabsf(f.v.x - prev[i].v.x) / .003f);
            }
        }
    }
    printf("Crawl joins: peak vx %.4f m/s, ax %.3f m/s^2\n", peak_v, peak_a);
    assert(peak_v < .190f && peak_a < 2.80f);
    printf("Crawl steady: %.2f..%.2f mm/s, peak %.3f m/s^2, ripple %.3f mm, margin %.3f mm\n",
           slow*1000, fast*1000, accel, (ahead-behind)*1000, clearance*1000);
    assert(slow > .020f && fast < .146f && accel < .95f);
    assert(ahead - behind < .01651f && clearance > .00926f);
}

static void verify_walk(void)
{
    begin();
    int count[4] = {0};
    const int expected[] = {Leg_Rear_Left, Leg_Front_Left, Leg_Rear_Right, Leg_Front_Right};
    for (int ms = 0; ms < 7200; ms += 3)
    {
        int id = sample(ms), t = ms%600;
        assert(crawl_active && fabsf(gait_param.term - 2.4f) < 1e-6f);
        const int lift = expected_lift_ms(ms);
        if (t > lift && t < lift + 360) assert(id == expected[ms/600%4]);
        if (t < lift || t > lift + 360) assert(id == -1);
        if (id >= 0) ++count[id];
        if (t == lift + 180)
        {
            const float expected_lift = id == Leg_Front_Right ? .040f : .035f;
            assert(fabsf(leg[id].Foot_Target.p.z - ground - expected_lift) < 1e-6f);
        }
        if (ms == 300) assert(fabsf(gait_param.step_length[Leg_Rear_Left] - .038f) < 1e-6f);
        if (ms == 900) assert(fabsf(gait_param.step_length[Leg_Front_Left] - .0965f) < 1e-6f);
        if (ms >= 2400 && t == 300)
            assert(fabsf(gait_param.step_length[id] - (id == 0 ? .1416f : .120f)) < 1e-6f);
        if (ms % 2400 == 1800 + lift + 360)
            assert(fabsf(leg[0].Foot_Target.p.x - crawl.land.shift_x + .0054f) < 1e-6f);
        if (ms > 0 && ms % 2400 == 0) assert(fabsf(leg[0].Foot_Target.p.x + .0204f) < 1e-6f);
        if (ms == 900) forward_gait = Trot; // 行走途中改变选择不能切步态
    }
    for (int i = 0; i < 4; ++i) assert(abs(count[i] - 360) <= 3);
}

// [Codex 修改] 跨 ±180° 保持起步朝向，CH1 打满时只按 IMU 纠偏，检查后蹬及实际落点。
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
        if (ms == 4500) assert(crawl.yaw_delta == .020f);
        if (ms == 7500) assert(crawl.yaw_delta == 0);
        if (ms == 8100) assert(crawl.yaw_delta == -.020f);
        if (ms == 8700) assert(crawl.yaw_delta == -.020f);
        if (ms == 12900) assert(crawl.yaw_delta == 0);
        if (ms == 3900 || ms == 6900 || ms == 12300)
        {
            // 分别为右后、右前、左后。右前加上额外行程后封顶 150 mm。
            const float expected = ms == 3900 ? .132f : (ms == 6900 ? .150f : .140f);
            assert(id == (ms == 3900 ? Leg_Rear_Right : (ms == 6900 ? Leg_Front_Right : Leg_Rear_Left)));
            assert(fabsf(gait_param.step_length[id] - expected) < 1e-6f);
        }
    }
    imu_fresh = true;
    Euler_Angle.Yaw = 0;
    g_sbus_channels[0] = 992;
}

// 跨过累计秒数 128、256 s 的精度变化点和多次 DWT 回绕，固定种子切换纠偏极值。
static void verify_long_crawl(dire_state direction)
{
    begin();
    Set_Walk_Dire(direction);
    uint32_t state = 1;
    float reverse = 0, peak_reverse = 0;
    for (int ms = 0; ms < 512 * 600; ms += 3)
    {
        if (ms % 600 == 300)
        {
            state = 1664525U * state + 1013904223U;
            Euler_Angle.Yaw = (state >> 31) ? 9.0f : -9.0f;
        }
        sample(ms);
        assert(crawl.slot == (ms / 600 + 2) % 4);
        assert(fabsf(crawl.profile.unload_s * 1000 - expected_lift_ms(ms)) < .001f);
        // 各取一条支撑腿抵消左右差动，避开左后迈步时的右前额外后蹬。
        const int id = crawl.order[crawl.slot];
        const int left = id == Leg_Rear_Left ? Leg_Front_Left : Leg_Rear_Left;
        const int right = id == Leg_Rear_Right ? Leg_Front_Right : Leg_Rear_Right;
        // 左转时右脚相对机身的 X 速度更小，倒退时纠偏方向也不变。
        if (ms % 600 == 300 && gait_param.yaw_correction_m != 0)
            assert((leg[left].Foot_Target.v.x - leg[right].Foot_Target.v.x) * gait_param.yaw_correction_m > 0);
        const float vx = 0.5f * (leg[left].Foot_Target.v.x + leg[right].Foot_Target.v.x);
        if (ms % 2400 == 0) reverse = 0;
        reverse += .003f * fmaxf(direction == Back ? -vx : vx, 0.0f);
        peak_reverse = fmaxf(peak_reverse, reverse);
    }
    printf("Crawl %s yaw: peak reverse travel %.3f mm per cycle\n", direction == Back ? "back" : "front", peak_reverse * 1000);
    assert(peak_reverse < .00141f);
    Euler_Angle.Yaw = 0;
}

// 实测脚位统一前偏或后偏 10 mm，检查两条右腿移重的方向、分段比例和共同推进速度。
static void verify_crawl_shift(dire_state direction, float offset)
{
    begin();
    Set_Walk_Dire(direction);
    const bool first = (direction == Front) == (offset > 0);
    const int start = first ? 3600 : 4200;
    const int lift = start + (first ? 135 : 105);
    float initial = 0;
    for (int ms = 0; ms < 7200; ms += 3)
    {
        feedback();
        if (ms >= 2400)
            for (int i = 0; i < 4; ++i)
            {
                foot f = leg[i].Foot;
                f.p.x += offset;
                feedback_leg(i, f);
            }
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        DogFSM();
        assert(GetNowDogState() == Walk && gait_param.Walk_State == Later);
        if (ms < 2400) continue;
        const int id = crawl.order[crawl.slot];
        const int ref = id == Leg_Rear_Left ? Leg_Front_Left : Leg_Rear_Left;
        assert(leg[ref].Foot_Target.v.x * crawl.sign <= 1e-6f);
        // 第五、六步必须实际抬脚，且实测脚位仍有支撑余量。
        if (ms == 2700 || ms == 3300)
        {
            const bool rear = (direction == Front) == (ms == 2700);
            assert(id == (rear ? Leg_Rear_Left : Leg_Front_Left));
            assert(gait_param.Leg_State[id] == Swing);
            if (rear == (offset > 0)) assert(crawl.lift.shift_x * offset < 0);
        }
        if (gait_param.Leg_State[id] == Swing)
            assert(gait_param.support.diagonal_margin_m > 0);
        if (ms == lift)
        {
            initial = gait_param.support.shift_x_m;
            assert(initial * offset < 0);
        }
        if (ms == lift + 360)
        {
            const float end = gait_param.support.shift_x_m;
            const float full = first ? initial : end;
            assert(fabsf(full) > .004f);
            assert(fabsf((first ? end : initial) - .30f * full) < 1e-6f);
        }
    }
}

// 在真实反馈链路注入 X 偏差，分别覆盖规划拦截、卸载后拦截和纠偏换向。
static void verify_crawl_support_stop(void)
{
    for (int mode = 0; mode < 6; ++mode)
    {
        Euler_Angle.Yaw = 0;
        begin();
        uint32_t state = 1;
        int blocked_ms = -1;
        for (int ms = 0; ms < 512 * 600; ms += 3)
        {
            const bool yaw_stress = mode == 2 || mode == 5;
            if (yaw_stress && ms % 600 == 300)
            {
                state = 1664525U * state + 1013904223U;
                Euler_Angle.Yaw = (state >> 31) ? 9.0f : -9.0f;
            }
            feedback();
            // 前两种偏差只在左前卸载前或卸载末段出现，当前斜边仍有余量，但落脚前将越界。
            float dx = ms >= (mode == 0 ? 600 : 714) ? -.020f : 0.0f;
            // 快速纠偏时，10 mm 可由左侧移重补足，15 mm 超出可补范围仍应拦截。
            if (yaw_stress) dx = mode == 2 ? .015f : .010f;
            // 第二轮右后、右前在卸载最后两拍失去支撑余量，分别检查 135、105 ms 的复查点。
            if (mode == 3) dx = ms >= 3729 ? .025f : 0.0f;
            if (mode == 4) dx = ms >= 4299 ? -.025f : 0.0f;
            float last_ff[4], last_z[4], last_vx[4];
            for (int i = 0; i < 4; ++i)
            {
                foot f = leg[i].Foot;
                f.p.x += dx;
                feedback_leg(i, f);
                last_ff[i] = gait_param.feedforward_z[i];
                last_z[i] = leg[i].Foot_Target.p.z;
                last_vx[i] = leg[i].Foot_Target.v.x;
            }
            Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
            DogFSM();
            if (mode == 5)
            {
                assert(GetNowDogState() == Walk && gait_param.Walk_State == Later);
                if (gait_param.Leg_State[crawl.order[crawl.slot]] == Swing)
                    assert(gait_param.support.diagonal_margin_m > 0);
                continue;
            }
            if (gait_param.Walk_State != WalkSupportBlocked)
            {
                if (mode < 2) assert(ms < 720);
                continue;
            }
            if (blocked_ms < 0) blocked_ms = ms;
            for (int i = 0; i < 4; ++i)
            {
                assert(gait_param.Leg_State[i] == Stance);
                assert(fabsf(leg[i].Foot_Target.p.z - last_z[i]) < .0014f);
                assert(fabsf(leg[i].Foot_Target.v.x - last_vx[i]) < .05f);
                assert(fabsf(gait_param.feedforward_z[i] - last_ff[i]) < 1.1f);
            }
            if (GetNowDogState() == Keep) break;
        }
        if (mode == 5)
        {
            Euler_Angle.Yaw = 0;
            continue;
        }
        assert(blocked_ms >= 0 && GetNowDogState() == Keep && crawl.paused);
        if (mode == 0) assert(blocked_ms == 600);
        if (mode == 1) assert(blocked_ms >= 720 && blocked_ms <= 723);
        if (mode == 3) assert(blocked_ms >= 3735 && blocked_ms <= 3738);
        if (mode == 4) assert(blocked_ms >= 4305 && blocked_ms <= 4308);
        for (int i = 0; i < 4; ++i)
        {
            assert(leg[i].Foot_Target.p.x == crawl.start_x[i]);
            assert(leg[i].Foot_Target.p.z == Upright_Support_Z(i));
            assert(gait_param.feedforward_z[i] == 0);
        }
        // 偏差消失，重新起步仍需从被拦截的那条腿开始。
        const int retry = crawl.order[crawl.slot];
        feedback();
        Euler_Angle.Yaw = 0;
        ChangeDogState(Walk);
        for (int t = 0; t <= 300; t += 3)
        {
            feedback();
            Time_Points_Param.Now_Tick += .003f;
            DogFSM();
        }
        assert(gait_param.Leg_State[retry] == Swing);
        assert(crawl.profile.unload_s == .120f && crawl.profile.recover_s == .120f);
        Request_Walk_Stop();
        for (int t = 303; t <= 690 && GetNowDogState() == Walk; t += 3)
        {
            feedback();
            Time_Points_Param.Now_Tick += .003f;
            DogFSM();
        }
        assert(GetNowDogState() == Keep);
    }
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
        const int id = ms < 1200 ? Leg_Front_Left : Leg_Front_Right;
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
        // 地面系结束前摆后，脚相对髋的速度应跟随支撑脚。
        if (t >= 420) assert(fabsf(leg[id].Foot_Target.v.x - leg[2].Foot_Target.v.x) < 1e-6f);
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
    command_reads = 0;
    for (int ms = 0; ms <= 2100; ms += 3)
    {
        // 边界前一拍松杆，左后首步结束后先减速再停稳。
        if (ms == 597) forward_requested = false;
        if (ms == 603) forward_requested = true;
        if (ms == 750)
        {
            assert(GetNowDogState() == Keep && Judge_Keep_State());
            ChangeDogState(Walk);
        }
        // 周期内短暂松杆，换腿前已回到前推，不打断行走。
        if (ms == 1110) forward_requested = false;
        if (ms == 1347) forward_requested = true;
        if (ms == 1650) Request_Walk_Stop();
        int id = sample(ms);
        if (ms < 600) assert(command_reads == 0);
        if (ms >= 600 && ms < 1350) assert(command_reads == 1);
        if (ms == 600) assert(crawl.entry_vx < 0.0f);
        if (ms == 663) assert(GetNowDogState() == Keep);
        if (ms == 1050) assert(id == Leg_Front_Left);
        if (ms == 1350) assert(command_reads == 2 && !crawl.paused);
        if (ms == 1650) assert(id == Leg_Rear_Right);
        // 右后换右前的边界仍有速度，停步要在 60 ms 内减到零。
        if (ms >= 1950 && ms <= 2010)
        {
            assert(id == -1 && GetNowDogState() == Walk);
            if (ms == 1950) assert(crawl.entry_vx < 0.0f);
            if (ms == 2010)
                for (int i = 0; i < 4; ++i)
                    assert(leg[i].Foot_Target.v.x == 0 && leg[i].Foot_Target.p.x == crawl.start_x[i]);
        }
        if (ms == 2013) assert(GetNowDogState() == Keep);
    }
    assert(GetNowDogState() == Keep && Judge_Keep_State());
}

// 三足后退与前进共用周期，换向先走完当前步，保持脚位后从刚落地的腿起步。
static void verify_crawl_reverse(dire_state direction, int slots)
{
    const int order[] = {Leg_Front_Left, Leg_Rear_Left, Leg_Front_Right, Leg_Rear_Right};
    const int stop = slots * 600, restart = stop + 150;
    int last = -1;
    begin();
    Set_Walk_Dire(direction);
    for (int ms = 0; ms < restart + 4800; ms += 3)
    {
        if (ms == stop - 3) forward_requested = false;
        if (ms == restart)
        {
            assert(GetNowDogState() == Keep && Judge_Keep_State());
            Set_Walk_Dire(direction == Front ? Back : Front);
            forward_requested = true;
            ChangeDogState(Walk);
        }
        const int id = sample(ms);
        if (ms >= stop && ms < restart)
        {
            assert(id == -1);
            continue;
        }
        assert(GetNowDogState() == Walk && crawl_active && gait_param.term == 2.4f);
        const int t = ms < stop ? ms : ms - restart;
        if (t % 600 != 300) continue;
        assert(id >= 0);
        if (ms < stop) last = id;
        if (ms == restart + 300) assert(id == last);
        if (gait_param.Dire == Back)
        {
            if (ms < stop) assert(id == order[ms / 600 % 4]);
            assert(crawl.rf_extra == 0.0f);
            if (t >= 2400) assert(fabsf(gait_param.step_length[id] + .120f) < 1e-6f);
            for (int i = 0; i < 4; ++i)
                if (id != i) assert(leg[i].Foot_Target.v.x > 0.0f);
        }
    }
}

// 检查 CH1 不影响直立 Trot 前后直行，停下后保持原脚位，随后选择 Crawl。
static void verify_trot_entry(dire_state direction, int ch1, dire_state next)
{
    begin();
    Set_Walk_Dire(direction);
    forward_gait = Trot;
    g_sbus_channels[0] = ch1;
    for (int ms = 0; ms <= 1230; ms += 3)
    {
        feedback();
        Time_Points_Param.Now_Tick = 9.0f + ms * .001f;
        if (ms == 900) gait_param.Walk_State = WalkCenterRequested;
        DogFSM();
        assert(!crawl_active && gait_param.term == 1.20f);
        assert(gait_param.yaw_correction_m == 0);
        if (ms == 300)
            assert(fabsf(gait_param.step_length[0] - gait_param.step_length[3] -
                         2.0f * gait_param.yaw_correction_m) < 1e-6f);
        if (ms == 300)
        {
            assert(gait_param.Leg_State[0] == Swing && gait_param.Leg_State[2] == Swing);
            assert(fabsf(leg[1].Foot_Target.p.z + .290f) < 1e-6f);
            assert(fabsf(leg[3].Foot_Target.p.z + .287f) < 1e-6f);
        }
    }
    assert(GetNowDogState() == Keep && Judge_Keep_State());
    forward_gait = Crawl;
    g_sbus_channels[0] = 992;
    Set_Walk_Dire(next);
    ChangeDogState(Walk);
    for (int ms = 1233; ms < 6100; ms += 3)
    {
        sample(ms);
        assert(crawl_active && GetNowDogState() == Walk);
    }
}

// 平地只模拟反馈，轨迹、收步选腿和承重判定均由真实状态机执行。
static void verify_posture_alignment(void)
{
    enum { Upright, Low, BlockShift, StuckX, Together, OneExtra, OldTarget, NoLoad,
           HighFoot, MovingFoot, OldTorque, LateLoad, LostSupport, SmallOffset, LowOffset, CaseCount };
    for (int mode = 0; mode < CaseCount; ++mode)
    {
        const bool low = mode == Low || mode == LowOffset;
        const int id = mode == Low ? Leg_Front_Right : Leg_Rear_Right;
        const float center = low ? -.030f : -.065f;
        const bool body_only = mode == Together || mode == SmallOffset || mode == LowOffset;
        const float displaced = center + (body_only || mode == OneExtra ? .040f : .065f);
        ResetDogFSM();
        posture_timed_out = false;
        ChangeDogState(low ? Squat : Stand);
        DogFSM();
        SetDogChangeAble(ENABLE);
        ChangeDogState(Keep);
        DogFSM();
        for (int i = 0; i < 4; ++i)
        {
            foot f = leg[i].Foot_Target;
            f.p.z = low ? ((i == 0 || i == 3) ? -.170f : -.200f) : ground;
            feedback_leg(i, f);
        }
        assert(Posture_Step_Mask() == 0);
        const bool common = mode == Together || mode == OneExtra;
        for (int i = 0; i < 4; ++i)
        {
            foot measured = leg[i].Foot;
            if (common || i == id) measured.p.x = displaced;
            if (mode == OneExtra && i == id) measured.p.x += .065f;
            feedback_leg(i, measured);
            if (mode != OldTarget) leg[i].Foot_Target.p.x = measured.p.x;
        }
        assert(Posture_Step_Mask() == (common ? 15U : (1U << id)));
        ChangeDogState(AlignFeet);
        DogFSM();
        bool lifted = false, returned = false, centered = false, checked_load = false;
        float last_x = leg[id].Foot_Target.p.x;
        for (int ms = 3; ms < 6000 && GetNowDogState() == AlignFeet; ms += 3)
        {
            Time_Points_Param.Now_Tick += .003f;
            const uint32_t elapsed = HAL_GetTick() - closing.tick;
            const bool landing = closing.phase == CheckLoad;
            if (landing) checked_load = true;
            if (closing.phase == CenterBody) centered = true;
            if (closing.phase == ShiftBack) returned = true;
            for (int i = 0; i < 4; ++i)
            {
                foot f = leg[i].Foot_Target;
                const float floor_z = low ? ((i == 0 || i == 3) ? -.170f : -.200f) : ground;
                if (i != id)
                {
                    assert(f.p.z < floor_z);
                    assert(fabsf(f.p.x - leg[3].Foot_Target.p.x) < 1e-6f);
                }
                else if (f.p.z > floor_z + .005f)
                    lifted = true;
                if (mode == BlockShift || (mode == StuckX && i == id))
                    f.p.x = i == id ? displaced : center;
                if (mode == OldTarget && i == id && !closing.swinging)
                {
                    // 目标在中心，实测偏 65 mm，卸载期间再移动 4 mm。
                    f.p.x = displaced + leg[3].Foot_Target.p.x - center;
                    if (closing.phase == CloseFoot) f.p.x += .004f * fminf(1, elapsed / 200.0f);
                }
                if (f.p.z < floor_z)
                {
                    f.p.z = floor_z;
                    f.v.z = 0;
                }
                float load = f.p.z > floor_z + .001f ? 0 : 24.525f;
                if (landing && i == id)
                {
                    if (mode == NoLoad || (mode == LateLoad && elapsed < 150)) load = 0;
                    if (mode == HighFoot) f.p.z += .020f;
                    if (mode == MovingFoot) f.v.z = .080f;
                    if (mode == LateLoad && elapsed < 210) assert(!returned);
                }
                if (mode == LostSupport && i == 0 && closing.phase == CloseFoot) load = 0;
                feedback_leg(i, f);
                if (!(landing && i == id && mode == OldTorque)) feedback_load(i, load);
            }
            DogFSM();
            assert(fabsf(leg[id].Foot_Target.p.x - last_x) < .0014f);
            last_x = leg[id].Foot_Target.p.x;
            if (mode == LateLoad && landing && closing.phase == ShiftBack) assert(elapsed >= 210);
            if (mode == OldTarget && closing.swinging)
                assert(fabsf(closing.lift.x - (displaced + closing.shift + .004f)) < 1e-5f);
            if (mode == Upright && leg[id].Foot_Target.p.z > ground + .019f)
            {
                CrawlSupport support;
                crawl_loads(id, 0, &support);
                assert(fabsf(-leg[0].VMC_Output_Force.z - support.load_n[0]) < .01f);
            }
        }
        const bool missed = mode == NoLoad || mode == HighFoot || mode == MovingFoot || mode == OldTorque;
        assert(GetNowDogState() == Keep && Is_Low_Posture() == low);
        assert(centered == (common || body_only));
        assert(lifted == (mode != BlockShift && !body_only && mode != LostSupport));
        assert(posture_timed_out == (missed || mode == BlockShift || mode == StuckX || mode == LostSupport));
        if (!posture_timed_out) assert(Posture_Step_Mask() == 0 && Judge_Keep_State());
        if (mode == StuckX) assert(keep_error_mask & (1U << id));
        if (missed) assert(checked_load && !returned && fabsf(leg[3].Foot_Target.p.x - center) > .03f);
        if (mode == LateLoad) assert(checked_load && returned);
    }
    posture_timed_out = false;
}

static void verify_squat(dire_state direction, Gait gait)
{
    ResetDogFSM();
    squat_enter();
    g_sbus_channels[0] = 192;
    SetDogChangeAble(ENABLE);
    ChangeDogState(Keep);
    DogFSM();
    forward_gait = gait;
    Set_Walk_Dire(direction);
    ChangeDogState(Walk);
    DogFSM();
    Time_Points_Param.Now_Tick += .300f;
    DogFSM();
    assert(!crawl_active && gait_param.term == 1.10f && gait_param.yaw_correction_m == 0);
    assert(fabsf(gait_param.step_length[0] - (direction == Back ? -.080f : .080f)) < 1e-6f);
    assert(gait_param.Leg_State[0] == Swing && gait_param.Leg_State[2] == Swing);
    Euler_Angle.Yaw -= 3.0f;
    g_sbus_channels[0] = 1792;
    Time_Points_Param.Now_Tick += .300f;
    DogFSM();
    assert(fabsf(gait_param.yaw_correction_m - .008f) < 1e-6f);
    Euler_Angle.Yaw += 3.0f;
    g_sbus_channels[0] = 992;
}

static void verify_gait_selection(void)
{
    for (int n = 1; n <= 8; ++n)
    {
        verify_crawl_reverse(Front, n);
        verify_crawl_reverse(Back, n);
    }
    verify_long_crawl(Back);
    for (int ch1 = 192; ch1 <= 1792; ch1 += 800)
    {
        verify_trot_entry(Front, ch1, Front);
        verify_trot_entry(Back, ch1, Front);
        verify_trot_entry(Front, ch1, Back);
        verify_trot_entry(Back, ch1, Back);
    }
    verify_squat(Front, Crawl);
    verify_squat(Back, Crawl);
    verify_squat(Front, Trot);
    verify_squat(Back, Trot);
    puts("PASS: upright directions, Crawl reversal and squat Trot");
}

int main(void)
{
    setbuf(stdout, NULL);
    leg_init();
    verify_gait_selection();
    verify_crawl_shift(Front, .010f);
    verify_crawl_shift(Front, -.010f);
    verify_crawl_shift(Back, .010f);
    verify_crawl_shift(Back, -.010f);
    verify_crawl_shift(Front, .014f);
    verify_crawl_shift(Front, -.014f);
    verify_crawl_shift(Back, .014f);
    verify_crawl_shift(Back, -.014f);
    puts("PASS: Crawl shift split and no reversal with +/-10 and +/-14 mm X feedback in both directions");
    verify_stand_level();
    verify_posture_alignment();
    puts("PASS: 15 posture alignment cases including load, position, velocity and timeout");
    verify_front_loads();
    verify_crawl_compensation();
    puts("PASS: stand leveling, crawl load and roll compensation");
    verify_crawl_join();
    trace = fopen("build/crawl_trace.csv","w");
    assert(trace);
    fprintf(trace,"ms,leg,swing,x_m,z_m,vx,vz,ff_n,hip_deg,knee_deg\n");
    verify_walk();
    fclose(trace);
    trace = NULL;
    verify_crawl_yaw();
    verify_long_crawl(Front);
    verify_crawl_support_stop();
    verify_front_contact();
    verify_restart();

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
