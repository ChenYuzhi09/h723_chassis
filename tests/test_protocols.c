#include <assert.h>
#include <math.h>
#include <string.h>
#include <stdio.h>
#include "referee_system.h"
#include "crc.h"
#include "rls.h"

/* 2026-12-07 提供裁判收包时间，主机协议测试使用固定时钟。 */
uint32_t bsp_time_ms(void) { return 0U; }

static uint16_t make_frame(uint8_t *frame, uint16_t cmd, const uint8_t *payload, uint16_t size)
{
  frame[0] = 0xA5; frame[1] = (uint8_t)size; frame[2] = (uint8_t)(size >> 8); frame[3] = 0;
  append_crc8_check_sum(frame, 5);
  frame[5] = (uint8_t)cmd; frame[6] = (uint8_t)(cmd >> 8);
  memcpy(frame + 7, payload, size);
  append_crc16_check_sum(frame, size + 9);
  return size + 9;
}

int main(void)
{
  uint8_t frame[256], data[32] = {0x43, 0x34, 0x12, 0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11};
  uint16_t n = make_frame(frame, GAME_STATUS_ID, data, 11);
  for (uint16_t split = 0; split <= n; split++)
  {
    referee_system_stream_reset(); memset(&referee_system_info, 0, sizeof(referee_system_info));
    referee_system_frame_update(frame, split);
    if (split < n) assert(referee_system_info.game_status.sync_time_stamp == 0);
    referee_system_frame_update(frame + split, n - split);
    assert(referee_system_info.game_status.sync_time_stamp == UINT64_C(0x1122334455667788));
    assert(referee_system_info.game_status.stage_remain_time == 0x1234);
  }
  /* 杂字节、坏 CRC、超长头之后继续找帧。 */
  uint8_t garbage[] = {1, 2, 0xA5, 0xFF, 0xFF, 0};
  uint8_t oversized[5] = {0xA5, 0xFF, 0xFF, 0, 0}; append_crc8_check_sum(oversized, 5);
  referee_system_stream_reset(); referee_system_frame_update(garbage, sizeof(garbage));
  referee_system_frame_update(oversized, sizeof(oversized));
  uint8_t bad[256]; memcpy(bad, frame, n); bad[n-1] ^= 1;
  referee_system_frame_update(bad, n); referee_system_frame_update(frame, n);
  assert(referee_system_info.game_status.sync_time_stamp == UINT64_C(0x1122334455667788));
  /* 连续传入超过原来 136 字节的帧串，最后一帧必须被解析。 */
  uint8_t burst[1000]; uint16_t used = 0;
  for (uint8_t i = 0; i < 40; i++) { data[0] = i; uint16_t size = make_frame(burst + used, GAME_RESULT_ID, data, 1); used += size; }
  referee_system_frame_update(burst, used);
  assert(referee_system_info.game_result.winner == 39);
  /* CRC 合法但负载过短，不得读取后面的内存或覆盖上一状态。 */
  uint64_t timestamp = referee_system_info.game_status.sync_time_stamp;
  n = make_frame(frame, GAME_STATUS_ID, data, 0); referee_system_frame_update(frame, n);
  assert(referee_system_info.game_status.sync_time_stamp == timestamp);
  uint8_t buff[7] = {1,2,3,4,0x34,0x12,7};
  n = make_frame(frame, ROBOT_BUFF_ID, buff, 7); referee_system_frame_update(frame, n);
  assert(referee_system_info.buff.recovery_buff == 1 && referee_system_info.buff.cooling_buff == 2);
  assert(referee_system_info.buff.attack_buff == 0x1234 && referee_system_info.buff.remaining_energy == 7);

  /* 2027 裁判协议的供电标志位于 0x0201 负载偏移 16，旧短帧不得刷新状态。 */
  referee_system_stream_reset();
  uint8_t robot_status[17] = { [10] = 80U, [12] = 1U, [16] = 2U };
  n = make_frame(frame, ROBOT_STATUS_ID, robot_status, 13U);
  referee_system_frame_update(frame, n);
  assert(!referee_power_rx.status_received);
  n = make_frame(frame, ROBOT_STATUS_ID, robot_status, sizeof(robot_status));
  referee_system_frame_update(frame, n);
  assert(referee_power_rx.status_received);
  assert(referee_system_info.robot_status.chassis_power_limit == 80U);
  assert(!referee_system_info.robot_status.mains_power_gimbal_output);
  assert(referee_system_info.robot_status.mains_power_chassis_output);

  /* 0x0202 的 14 字节负载在偏移 8 提供缓冲能量。 */
  uint8_t power_heat[14] = { [8] = 0x23, [9] = 0x01 };
  n = make_frame(frame, POWER_HEAT_ID, power_heat, sizeof(power_heat) - 1U);
  referee_system_frame_update(frame, n);
  assert(!referee_power_rx.buffer_received);
  n = make_frame(frame, POWER_HEAT_ID, power_heat, sizeof(power_heat));
  referee_system_frame_update(frame, n);
  assert(referee_power_rx.buffer_received && referee_system_info.power_heat_data.buffer_energy == 0x123U);

  /* 一、二、四参数都必须收敛，验证向量分配和完整的协方差更新。 */
  for (uint8_t dim = 1; dim <= 4; dim *= 2)
  {
    RecursiveLeastSquaresInfo rls;
    rls_init(&rls, dim, dim, 1); assert(rls.mat_status == MATRIX_OK);
    rls.lamda = 0.995f;
    for (unsigned sample = 0; sample < 2000; sample++)
    {
      float y = 0;
      for (uint8_t j = 0; j < dim; j++) { rls.data.X[j] = sinf((sample + 1) * (j + 1) * 0.37f); y += (j + 2) * rls.data.X[j]; }
      rls.data.Y[0] = y; rls_update(&rls); assert(rls.mat_status == MATRIX_OK);
    }
    for (uint8_t j = 0; j < dim; j++) assert(fabsf(rls.data.W[j] - (j + 2)) < 0.001f);
    float old_w = rls.data.W[0], old_p = rls.data.P[0];
    rls.lamda = 0; rls_update(&rls); assert(rls.mat_status != MATRIX_OK);
    assert(rls.data.W[0] == old_w && rls.data.P[0] == old_p);
    rls.lamda = 1; rls.data.X[0] = NAN; rls_update(&rls); assert(rls.mat_status != MATRIX_OK);
    rls_deinit(&rls);
    rls_init(&rls, dim, dim + 1, 1); assert(rls.mat_status == MATRIX_SIZE_ERROR); rls_deinit(&rls);
    rls_init(&rls, dim, dim, 2); assert(rls.mat_status == MATRIX_SIZE_ERROR); rls_deinit(&rls);
  }
  puts("protocols and RLS passed");
  return 0;
}
