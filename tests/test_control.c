#include <stdio.h>
#include <assert.h>
#include <float.h>
#include <math.h>
#include <string.h>
#include "test_hal.h"
#include "motor.h"
/* 使用实际底盘模块和解码器验证模式、运动学与 PID。 */
#include "../User/App/Module/chassis.c"

/* 2026-11-18 给控制测试提供已经解码的遥控快照。 */
void remote_chassis_snapshot(RemoteInfo *snapshot) { remote_snapshot(&remote_ctrl, snapshot); }
DjiMotorInfo chassis_motor[4];
DmMotorInfo dm_yaw_motor;

InsInfo ins_info = { .valid=true };
uint32_t test_primask;
static uint32_t now = 1U;
/* 2026-12-04 用新鲜遥控、惯性测量单元和云台反馈执行完整底盘周期。 */
static VehicleMode update_target_with_fresh_feedback(void)
{
    RemoteInfo snapshot;
    remote_snapshot(&remote_ctrl, &snapshot);
    snapshot.received_frame = true;
    snapshot.last_update_ms = now;
    ins_info.last_update_ms = now;
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad;
    dm_yaw_motor.data.last_update_ms = now;
    return chassis_update(&snapshot);
}
uint32_t bsp_time_ms(void) { return now; }
TickType_t xTaskGetTickCount(void) { return now; }
void vTaskDelayUntil(TickType_t *last,TickType_t step) { *last += step; }
void usart_vofa_justfloat_transmit(float a,float b,float c) { UNUSED(a);UNUSED(b);UNUSED(c); }
bool dji_motor_is_online(const DjiMotorInfo *m)
{
    return m->data.last_update_ms != 0U && now - m->data.last_update_ms < MOTOR_TIMEOUT_MS;
}
static void frame(uint8_t *buf, uint8_t sw)
{
  memset(buf, 0, REMOTE_RX_FRAME_LENGTH);
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
  buf[0] = 0x0F;
  for (unsigned ch = 0; ch < 16; ch++)
  {
    unsigned value = ch == 4 ? (sw == REMOTE_SWITCH_DOWN ? 1700U : 1024U) : 1024U;
    for (unsigned b = 0; b < 11; b++) if (value & (1U << b)) buf[1+(ch*11+b)/8] |= 1U << ((ch*11+b)%8);
  }
#else
  buf[1]=4;buf[2]=32;buf[4]=1;buf[5]=(uint8_t)(8U | sw<<4 | REMOTE_SWITCH_MID<<6);buf[17]=4;
#endif
}
static void feed(uint8_t *buf) { assert(remote_control_decode(buf, REMOTE_RX_FRAME_LENGTH, &remote_ctrl)); }
static void test_chassis_translation(void)
{
    const int forward[4]={-1,-1,1,1}, left[4]={-1,1,1,-1};
    chassis_init();
    chassis_wheel_output_update(&chassis);
    for(unsigned i=0;i<4;i++) assert(chassis.output.wheel_current_raw[i]==0);
    for(unsigned direction=0;direction<4;direction++) {
        chassis_init();
        chassis.status.mode=CHASSIS_MODE_FOLLOW;
        float sign=direction<2?1.0f:-1.0f;
        if(direction%2==0) chassis.target.vx_m_s=sign;
        else chassis.target.vy_m_s=sign;
        chassis_wheel_target_update(&chassis);
        chassis_wheel_output_update(&chassis);
        float expected=0.707106781f*60.0f*M3508_GEAR_RATIO/(6.283185307f*CHASSIS_WHEEL_RADIUS_M);
        for(unsigned i=0;i<4;i++) {
            int wheel_sign=(direction%2==0?forward[i]:left[i]);
            assert(fabsf(chassis.target.motor_rpm[i]-sign*wheel_sign*expected)<0.01f);
            assert(chassis.output.wheel_current_raw[i]*sign*wheel_sign>0);
        }
    }
    chassis_init();
    chassis.status.mode=CHASSIS_MODE_FOLLOW;
    chassis.target.vx_m_s=100;
    chassis.target.vy_m_s=100;
    chassis_wheel_target_update(&chassis);
    chassis_wheel_output_update(&chassis);
    assert(chassis.target.motor_rpm[1]==0 && chassis.target.motor_rpm[3]==0);
    assert(fabsf(chassis.target.motor_rpm[0]+CHASSIS_MAX_MOTOR_RPM)<0.01f);
    assert(fabsf(chassis.target.motor_rpm[2]-CHASSIS_MAX_MOTOR_RPM)<0.01f);
    for(unsigned i=0;i<4;i++) {
        chassis_motor[i].data.velocity=(int16_t)chassis.target.motor_rpm[i];
        pid_clear(&chassis.wheel_pid[i]);
    }
    chassis_wheel_measure_update(&chassis);
    chassis_wheel_target_update(&chassis);
    chassis_wheel_output_update(&chassis);
    for(unsigned i=0;i<4;i++) assert(fabsf((float)chassis.output.wheel_current_raw[i])<=1);
    assert(remote_get_stick_normalized(NULL, REMOTE_STICK_LEFT_Y)==0);
    assert(remote_get_stick_normalized(&remote_ctrl, (RemoteStick)99)==0);
    const int16_t inputs[]={-1000,-660,-330,-10,0,10,330,660,1000};
    for(unsigned i=0;i<sizeof(inputs)/sizeof(inputs[0]);i++) {
        remote_ctrl.dt7_rc.ch[3]=inputs[i];
        remote_ctrl.at9s_rc.ch[2]=inputs[i];
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
        float expected=(float)inputs[i]/AT9S_STICK_MAX;
#else
        float expected=(float)inputs[i]/DT7_STICK_MAX;
#endif
        if(inputs[i]>=-10 && inputs[i]<=10) expected=0;
        if(expected>1) expected=1;
        if(expected<-1) expected=-1;
        assert(fabsf(remote_get_stick_normalized(&remote_ctrl, REMOTE_STICK_LEFT_Y)-expected)<1e-6f);
        assert(remote_get_stick(&remote_ctrl, REMOTE_STICK_LEFT_Y)==inputs[i]);
    }
    memset(&remote_ctrl,0,sizeof(remote_ctrl));
    remote_ctrl.dt7_rc.s[0]=remote_ctrl.dt7_rc.s[1]=REMOTE_SWITCH_MID;
    remote_ctrl.at9s_rc.s[0]=remote_ctrl.at9s_rc.s[1]=REMOTE_SWITCH_MID;
    /* 右杆由上板控制云台，左杆控制底盘平移。 */
    remote_ctrl.dt7_rc.ch[0]=500; remote_ctrl.dt7_rc.ch[1]=-500;
    remote_ctrl.at9s_rc.ch[0]=500; remote_ctrl.at9s_rc.ch[1]=-500;
    update_target_with_fresh_feedback();
    assert(chassis.target.vx_m_s==0 && chassis.target.vy_m_s==0);
    assert(chassis.target.wz_rad_s==0);
    remote_ctrl.dt7_rc.ch[3]=-660; remote_ctrl.dt7_rc.ch[2]=-660;
    remote_ctrl.at9s_rc.ch[2]=-660; remote_ctrl.at9s_rc.ch[3]=-660;
    update_target_with_fresh_feedback();
    assert(chassis.target.vx_m_s==CHASSIS_MAX_SPEED_M_S);
    assert(chassis.target.vy_m_s==-CHASSIS_MAX_SPEED_M_S);
    puts("chassis translation, speed limit, four PID loops and left-stick mapping passed");
    memset(chassis_motor,0,sizeof(chassis_motor));
    memset(&remote_ctrl,0,sizeof(remote_ctrl));
    chassis_init();
}

static void set_switches(uint8_t a, uint8_t b)
{
    remote_ctrl.dt7_rc.s[0]=remote_ctrl.at9s_rc.s[0]=a;
    remote_ctrl.dt7_rc.s[1]=remote_ctrl.at9s_rc.s[1]=b;
}

static void test_modes_and_rotation(void)
{
    const uint8_t switches[]={REMOTE_SWITCH_UP,REMOTE_SWITCH_MID,REMOTE_SWITCH_DOWN,0};
    memset(&remote_ctrl,0,sizeof(remote_ctrl));
    for(unsigned a=0;a<4;a++) for(unsigned b=0;b<4;b++) {
        chassis_init();
        set_switches(switches[a],switches[b]);
        remote_ctrl.dt7_rc.ch[3]=remote_ctrl.at9s_rc.ch[2]=-330;
        remote_ctrl.dt7_rc.ch[0]=remote_ctrl.at9s_rc.ch[0]=330;
        for(unsigned i=0;i<4;i++) {
            chassis.measure.motor_rpm[i]=100;
            (void)pid_calculate(&chassis.wheel_pid[i],500,0);
        }
        const VehicleMode remote_mode = update_target_with_fresh_feedback();
        const bool expected_drive = a<2 && b<2;
        if ((a == 2 && b < 2) || (a < 2 && b == 2)) {
            assert(remote_mode == VEHICLE_STATIONARY_EXTENDED || remote_mode == VEHICLE_STATIONARY_FOLDED);
        } else if (!expected_drive) {
            assert(remote_mode == VEHICLE_OFF);
        }
        if(expected_drive) {
            assert(chassis.status.mode==((a==0&&b==0)?CHASSIS_MODE_SPIN:CHASSIS_MODE_FOLLOW));
            assert(chassis.target.vx_m_s>0);
            if(a==0&&b==0) assert(chassis.target.wz_rad_s==CHASSIS_SPIN_RATE_RAD_S);
            else assert(chassis.target.wz_rad_s==0);
        } else {
            assert(chassis.status.mode==CHASSIS_MODE_OFF);
            assert(chassis.target.vx_m_s==0 && chassis.target.vy_m_s==0 && chassis.target.wz_rad_s==0);
            for(unsigned i=0;i<4;i++) {
                assert(chassis.output.wheel_current_raw[i]==0 && chassis.target.motor_rpm[i]==0);
                assert(pid_calculate(&chassis.wheel_pid[i],0,0)==0);
            }
        }
    }
    /* 两个方向纯旋转时四轮同号，数量由实际几何公式独立计算。 */
    memset(&remote_ctrl,0,sizeof(remote_ctrl));
    set_switches(REMOTE_SWITCH_MID,REMOTE_SWITCH_MID);
    for(int sign=-1;sign<=1;sign+=2) {
        chassis_init();
        chassis.status.mode=CHASSIS_MODE_FOLLOW;
        chassis.target.wz_rad_s=(float)sign;
        chassis_wheel_target_update(&chassis);
        chassis_wheel_output_update(&chassis);
        float expected=sign*CHASSIS_CENTER_TO_WHEEL_M*60*M3508_GEAR_RATIO/(2*PI*CHASSIS_WHEEL_RADIUS_M);
        for(unsigned i=0;i<4;i++) assert(fabsf(chassis.target.motor_rpm[i]-expected)<0.01f);
    }
    /* 右杆上下没有指令；小陀螺忽略右杆并保留平移，混合运动统一限速。 */
    remote_ctrl.dt7_rc.ch[0]=remote_ctrl.at9s_rc.ch[0]=0;
    remote_ctrl.dt7_rc.ch[1]=remote_ctrl.at9s_rc.ch[1]=660;
    update_target_with_fresh_feedback();
    assert(chassis.target.wz_rad_s==0);
    set_switches(REMOTE_SWITCH_UP,REMOTE_SWITCH_UP);
    remote_ctrl.dt7_rc.ch[3]=remote_ctrl.at9s_rc.ch[2]=-660;
    remote_ctrl.dt7_rc.ch[2]=remote_ctrl.at9s_rc.ch[3]=-660;
    update_target_with_fresh_feedback();
    assert(chassis.target.vx_m_s>0 && chassis.target.vy_m_s<0);
    assert(chassis.target.wz_rad_s==CHASSIS_SPIN_RATE_RAD_S);
    float x=chassis.target.vx_m_s*INV_SQRT_2,y=chassis.target.vy_m_s*INV_SQRT_2;
    float r=CHASSIS_SPIN_RATE_RAD_S*CHASSIS_CENTER_TO_WHEEL_M;
    float raw[4]={-x-y+r,-x+y+r,x+y+r,x-y+r};
    const float rpm_per_m_s=60.0f*M3508_GEAR_RATIO/(2.0f*PI*CHASSIS_WHEEL_RADIUS_M);
    float largest=CHASSIS_MAX_MOTOR_RPM/rpm_per_m_s;
    for(unsigned i=0;i<4;i++) largest=fmaxf(largest,fabsf(raw[i]));
    for(unsigned i=0;i<4;i++) assert(fabsf(chassis.target.motor_rpm[i]-raw[i]/largest*CHASSIS_MAX_MOTOR_RPM)<0.02f);
    set_switches(REMOTE_SWITCH_DOWN,REMOTE_SWITCH_DOWN);
    update_target_with_fresh_feedback();
    for(unsigned i=0;i<4;i++) assert(chassis.output.wheel_current_raw[i]==0);
    set_switches(REMOTE_SWITCH_MID,REMOTE_SWITCH_MID);
    memset(remote_ctrl.dt7_rc.ch,0,sizeof(remote_ctrl.dt7_rc.ch));
    memset(remote_ctrl.at9s_rc.ch,0,sizeof(remote_ctrl.at9s_rc.ch));
    update_target_with_fresh_feedback();
    for(unsigned i=0;i<4;i++) assert(chassis.output.wheel_current_raw[i]==0);
    puts("all switch pairs, rotation directions, spin translation, disable and re-enable passed");
}

/* 2026-11-23 验证车头跟随只使用编码器相对角和底盘陀螺仪角速度。 */
static void test_can_heading_feedback(void)
{
    chassis_init();
    /* 本段只验证角度来自编码器相对角、阻尼来自底盘角速度；积分路径在下面单独测试。 */
    chassis_heading_param.ki = 0.0f;
    memset(&remote_ctrl, 0, sizeof(remote_ctrl));
    set_switches(REMOTE_SWITCH_MID, REMOTE_SWITCH_MID);
    remote_ctrl.received_frame = true;
    remote_ctrl.last_update_ms = now;
    remote_ctrl.dt7_rc.ch[3] = remote_ctrl.at9s_rc.ch[2] = -330;

    ins_info.valid = true;
    ins_info.last_update_ms = now;
    ins_info.control.angle_rad.yaw = 0.0f;
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW] = 0.0f;
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad + 0.2f;
    dm_yaw_motor.data.last_update_ms = now;
    chassis_update(&remote_ctrl);
    const float follow_rate = chassis.target.wz_rad_s;
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW && follow_rate > 0.0f);

    ins_info.control.angle_rad.yaw = 2.0f;
    chassis_update(&remote_ctrl);
    assert(chassis.target.wz_rad_s == follow_rate);
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW] = 0.5f;
    chassis_update(&remote_ctrl);
    assert(fabsf(chassis.target.wz_rad_s - (follow_rate - 0.5f * chassis_heading_param.kd)) < 1e-6f);

    chassis_heading_param.kp = 0.0f;
    chassis_heading_param.ki = 2.0f;
    chassis_heading_param.limit_integral = 0.001f;
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW] = 0.0f;
    chassis_update(&remote_ctrl);
    assert(fabsf(chassis.target.wz_rad_s - 0.0004f) < 1e-6f);

    chassis_heading_param.limit_output = 0.0005f;
    for (unsigned i = 0; i < 6; ++i)
    {
        chassis_update(&remote_ctrl);
    }
    assert(fabsf(chassis.heading.error_integral - 0.0002f) < 1e-6f);

    chassis_heading_param.limit_output = 3.0f;
    for (unsigned i = 0; i < 6; ++i)
    {
        chassis_update(&remote_ctrl);
    }
    assert(fabsf(chassis.target.wz_rad_s - 0.002f) < 1e-6f);
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad - 0.2f;
    chassis_update(&remote_ctrl);
    assert(fabsf(chassis.heading.error_integral - 0.0008f) < 1e-6f);

    set_switches(REMOTE_SWITCH_UP, REMOTE_SWITCH_UP);
    chassis_update(&remote_ctrl);
    assert(chassis.status.mode == CHASSIS_MODE_SPIN && chassis.heading.error_integral == 0.0f);
    set_switches(REMOTE_SWITCH_MID, REMOTE_SWITCH_MID);
    chassis_update(&remote_ctrl);
    assert(chassis.heading.error_integral < 0.0f);
    chassis_heading_param.ki = 0.0f;
    chassis_update(&remote_ctrl);
    assert(chassis.heading.error_integral == 0.0f && chassis.target.wz_rad_s == 0.0f);
    chassis_heading_param.ki = 2.0f;
    chassis_update(&remote_ctrl);

    ins_info.last_update_ms = now - INS_FEEDBACK_TIMEOUT_MS;
    chassis_update(&remote_ctrl);
    assert(!chassis.measure.imu_valid && chassis.status.mode == CHASSIS_MODE_FOLLOW);
    assert(chassis.target.wz_rad_s < 0.0f);
}

/* 2026-12-18 跟随档取消 ±2° 驻车死区，验证小角差下仍连续闭环对准云台。 */
static void test_chassis_follow_continuous(void)
{
    chassis_init();
    memset(&remote_ctrl, 0, sizeof(remote_ctrl));
    memset(chassis_motor, 0, sizeof(chassis_motor));
    set_switches(REMOTE_SWITCH_MID, REMOTE_SWITCH_MID);
    remote_ctrl.received_frame = true;
    remote_ctrl.last_update_ms = now;
    ins_info.valid = true;
    ins_info.last_update_ms = now;
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad;
    dm_yaw_motor.data.last_update_ms = now;
    for (unsigned i = 0; i < WHEEL_COUNT; i++) {
        chassis_motor[i].data.last_update_ms = now;
    }

    chassis_motor[0].data.velocity = 100;
    chassis_update(&remote_ctrl);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW && chassis.parking.state == CHASSIS_PARK_OFF);
    assert(chassis.target.wz_rad_s == 0.0f && chassis.target.motor_rpm[0] == 0.0f);
    assert(chassis.output.wheel_current_raw[0] < 0);

    chassis_motor[0].data.velocity = 0;
    chassis_update(&remote_ctrl);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.output.wheel_current_raw[0] <= 0);

    /* 0.03 rad 约 1.7°，旧逻辑会直接驻车；现在应继续输出跟随角速度。 */
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad + 0.03f;
    chassis_update(&remote_ctrl);
    assert(chassis.parking.state == CHASSIS_PARK_OFF);
    assert(fabsf(chassis.target.wz_rad_s - chassis_heading_param.kp * 0.03f) < 1e-4f);
    assert(chassis.target.motor_rpm[0] > 0.0f);

    /* 平移输入与跟随同时生效，退出平移后仍按角差继续对准。 */
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad + 0.2f;
    remote_ctrl.dt7_rc.ch[3] = remote_ctrl.at9s_rc.ch[2] = -330;
    chassis_update(&remote_ctrl);
    assert(chassis.parking.state == CHASSIS_PARK_OFF);
    assert(chassis.target.vx_m_s > 0.0f && chassis.target.wz_rad_s > 0.0f);
    remote_ctrl.dt7_rc.ch[3] = remote_ctrl.at9s_rc.ch[2] = 0;
    chassis_update(&remote_ctrl);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.target.wz_rad_s > 0.0f);
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad;
    chassis.heading.error_integral = 0.0f;
    chassis_update(&remote_ctrl);
    assert(chassis.parking.state == CHASSIS_PARK_OFF && chassis.target.wz_rad_s == 0.0f);

    set_switches(REMOTE_SWITCH_DOWN, REMOTE_SWITCH_DOWN);
    chassis_update(&remote_ctrl);
    assert(chassis.status.mode == CHASSIS_MODE_OFF && chassis.parking.state == CHASSIS_PARK_OFF);
    for (unsigned i = 0; i < WHEEL_COUNT; i++) {
        assert(chassis.output.wheel_current_raw[i] == 0);
    }

    set_switches(REMOTE_SWITCH_UP, REMOTE_SWITCH_UP);
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad + 0.2f;
    chassis_update(&remote_ctrl);
    assert(chassis.status.mode == CHASSIS_MODE_SPIN && chassis.parking.state == CHASSIS_PARK_OFF);
    assert(chassis.target.wz_rad_s == CHASSIS_SPIN_RATE_RAD_S);
}

static void test_chassis_snapshot_cycle(void)
{
    chassis_init();
    memset(&remote_ctrl,0,sizeof(remote_ctrl));
    set_switches(REMOTE_SWITCH_MID,REMOTE_SWITCH_MID);
    remote_ctrl.received_frame = true;
    remote_ctrl.last_update_ms = now;
    remote_ctrl.dt7_rc.ch[3]=remote_ctrl.at9s_rc.ch[2]=-330;
    RemoteInfo snapshot;
    remote_snapshot(&remote_ctrl,&snapshot);
    /* 模块必须使用调用方提供的快照，不能重新读取全局遥控器。 */
    set_switches(REMOTE_SWITCH_DOWN,REMOTE_SWITCH_DOWN);
    ins_info.valid=true;
    ins_info.last_update_ms=now;
    ins_info.control.angle_rad.yaw=0;
    ins_info.imu.gyro_rad_s[IMU_GYRO_INDEX_YAW]=0;
    dm_yaw_motor.data.position = chassis_calibration.gimbal_yaw_zero_rad;
    dm_yaw_motor.data.last_update_ms = now;
    for(unsigned i=0;i<4;i++) chassis_motor[i].data.velocity=(int16_t)(10+i);
    chassis_update(&snapshot);
    assert(chassis.status.mode==CHASSIS_MODE_FOLLOW);
    assert(chassis.target.vx_m_s>0 && chassis.target.motor_rpm[0]<0);
    for(unsigned i=0;i<4;i++) {
        assert(chassis.measure.motor_rpm[i]==(float)(10+i));
        assert(chassis.output.wheel_current_raw[i]!=0);
    }

    ins_info.valid = false;
    chassis_update(&snapshot);
    assert(!chassis.measure.imu_valid && chassis.measure.gimbal_yaw_valid);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW && chassis.output.wheel_current_raw[0] != 0);
    ins_info.valid = true;
    dm_yaw_motor.data.last_update_ms = 0U;
    chassis_update(&snapshot);
    assert(chassis.measure.imu_valid && !chassis.measure.gimbal_yaw_valid);
    assert(chassis.status.mode == CHASSIS_MODE_FOLLOW && chassis.output.wheel_current_raw[0] != 0);

    remote_snapshot(&remote_ctrl,&snapshot);
    chassis_update(&snapshot);
    assert(chassis.status.mode==CHASSIS_MODE_OFF);
    for(unsigned i=0;i<4;i++) {
        assert(chassis.target.motor_rpm[i]==0 && chassis.output.wheel_current_raw[i]==0);
        assert(pid_calculate(&chassis.wheel_pid[i],0,0)==0);
    }
    chassis_init();
    memset(chassis_motor,0,sizeof(chassis_motor));
    puts("chassis snapshot cycle, feedback, PID output and disable passed");
}

/* 2026-12-04 验证四轮测速能抵消原地旋转，并拒绝过期反馈。 */
static void test_chassis_speed_estimate(void)
{
    const int16_t translation_rpm[WHEEL_COUNT] = {-1200, -800, 1200, 800};
    chassis_init();
    assert(isnan(chassis.measure.speed_m_s));
    for (uint8_t wheel = 0; wheel < WHEEL_COUNT; wheel++)
    {
        chassis_motor[wheel].data.last_update_ms = now;
        chassis_motor[wheel].data.velocity = (int16_t) (translation_rpm[wheel] * motor_direction[wheel]);
    }
    chassis_wheel_measure_update(&chassis);
    assert(fabsf(chassis.measure.speed_m_s - 0.53087f) < 0.0001f);

    for (uint8_t wheel = 0; wheel < WHEEL_COUNT; wheel++)
    {
        chassis_motor[wheel].data.velocity = (int16_t) ((translation_rpm[wheel] + 500) * motor_direction[wheel]);
    }
    chassis_wheel_measure_update(&chassis);
    assert(fabsf(chassis.measure.speed_m_s - 0.53087f) < 0.0001f);

    for (uint8_t wheel = 0; wheel < WHEEL_COUNT; wheel++)
    {
        chassis_motor[wheel].data.velocity = (int16_t) (500 * motor_direction[wheel]);
    }
    chassis_wheel_measure_update(&chassis);
    assert(chassis.measure.speed_m_s == 0.0f);

    chassis_motor[WHEEL_RIGHT_REAR].data.last_update_ms = now - MOTOR_TIMEOUT_MS;
    chassis_wheel_measure_update(&chassis);
    assert(isnan(chassis.measure.speed_m_s));
    memset(chassis_motor, 0, sizeof(chassis_motor));
}

int main(void)
{
  chassis_calibration.translation_offset_deg = 0;
  test_chassis_translation();
  test_modes_and_rotation();
  test_can_heading_feedback();
  test_chassis_follow_continuous();
  test_chassis_speed_estimate();
  test_chassis_snapshot_cycle();
  uint8_t buf[REMOTE_RX_FRAME_LENGTH];
  frame(buf, REMOTE_SWITCH_MID); feed(buf);
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
  remote_ctrl.at9s_rc.ch[2] = 100;
  const float expected_vx_m_s = -100.0f / AT9S_STICK_MAX * CHASSIS_MAX_SPEED_M_S;
#else
  remote_ctrl.dt7_rc.ch[3] = 100;
  const float expected_vx_m_s = -100.0f / DT7_STICK_MAX * CHASSIS_MAX_SPEED_M_S;
#endif
  chassis_init();
  chassis_motor[0].data.velocity = 0;
  update_target_with_fresh_feedback();
  assert(fabsf(chassis.target.vx_m_s - expected_vx_m_s) < 1e-6f);
  assert(chassis.target.vy_m_s == 0.0f);
  assert(chassis.output.wheel_current_raw[0] != 0);
  now += 200U;
  remote_message_monitor(&remote_ctrl);
  assert(!remote_is_online(&remote_ctrl) && remote_ctrl.rc_lost);
  assert(remote_get_stick(&remote_ctrl, REMOTE_STICK_LEFT_Y) == 100);
  assert(remote_get_switch(&remote_ctrl, 0) == REMOTE_SWITCH_MID);
  uint32_t losses = remote_ctrl.loss_count;
  memset(buf, 0, sizeof(buf));
  assert(!remote_control_decode(buf, sizeof(buf), &remote_ctrl));
  assert(remote_get_stick(&remote_ctrl, REMOTE_STICK_LEFT_Y) == 100);
  assert(remote_ctrl.loss_count == losses);
  chassis_update(&remote_ctrl);
  assert(chassis.status.mode == CHASSIS_MODE_OFF && chassis.output.wheel_current_raw[0] == 0);
  frame(buf, REMOTE_SWITCH_MID); feed(buf);
  assert(remote_is_online(&remote_ctrl));
  now += 199; remote_message_monitor(&remote_ctrl); assert(remote_is_online(&remote_ctrl));
  now++; remote_message_monitor(&remote_ctrl); assert(!remote_is_online(&remote_ctrl));
  now = UINT32_MAX - 50; feed(buf); now = 30;
  assert(remote_is_online(&remote_ctrl)); now = 150; assert(!remote_is_online(&remote_ctrl));
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
  frame(buf, REMOTE_SWITCH_DOWN); buf[5] &= 0xCF;
  assert(!remote_control_decode(buf,sizeof(buf),&remote_ctrl));
  frame(buf, REMOTE_SWITCH_DOWN); buf[0] = 0; buf[1] &= 0xF8;
  assert(!remote_control_decode(buf,sizeof(buf),&remote_ctrl));
#endif
  PidInfo pid = {0}; float p[7]={1,0,0,0,0,100,100};
  pid_init(&pid,PID_POSITION,p); assert(pid_calculate(&pid,50,0)==50);
  assert(pid_calculate(&pid,NAN,0)==0 && pid.error_handler.error_count==1);
  assert(pid_calculate(&pid,2,0)==2); assert(pid_calculate(&pid,INFINITY,0)==0);
  assert(pid_calculate(&pid,FLT_MAX,-FLT_MAX)==0);
  p[4]=1;pid_init(&pid,PID_POSITION,p);assert(pid_calculate(&pid,10,0)==10);assert(pid_calculate(&pid,0.1f,0)==0);
  p[2]=1;p[3]=0.5f;p[4]=0;pid_init(&pid,PID_POSITION,p);(void)pid_calculate(&pid,10,0);
  pid_clear(&pid);assert(pid_calculate(&pid,0,0)==0);
  p[0]=NAN;pid_init(&pid,PID_POSITION,p);assert(pid.error_handler.status==PID_FAILED_INIT && pid_calculate(&pid,10,0)==0);
  puts("remote status, retained values, direct control and PID passed");return 0;
}
