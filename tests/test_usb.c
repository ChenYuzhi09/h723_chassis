#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "usbd_cdc_if.h"
#include "minipc.h"
uint32_t test_primask;
USBD_HandleTypeDef hUsbDeviceHS;
static USBD_CDC_HandleTypeDef cdc;
static uint8_t *submitted;
static uint16_t submitted_len;
static unsigned receive_rearms;
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *dev, uint8_t *buf, uint16_t len) { UNUSED(dev); submitted = buf; submitted_len = len; return USBD_OK; }
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *dev, uint8_t *buf) { UNUSED(dev); UNUSED(buf); return USBD_OK; }
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *dev) { UNUSED(dev); cdc.TxState = 1; return USBD_OK; }
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *dev) { UNUSED(dev); receive_rearms++; return USBD_OK; }
int main(void)
{
  uint8_t tx[] = {1,2,3,4,5};
  assert(mini_pc_transmit_info(tx, sizeof(tx)) == USBD_FAIL);
  assert(test_primask == 0);
  hUsbDeviceHS.pClassData = &cdc;
  assert(mini_pc_transmit_info(tx, sizeof(tx)) == USBD_FAIL);
  hUsbDeviceHS.dev_state = USBD_STATE_CONFIGURED;
  assert(mini_pc_transmit_info(NULL, 5) == USBD_FAIL);
  assert(mini_pc_transmit_info(tx, 0) == USBD_FAIL);
  assert(mini_pc_transmit_info(tx, APP_TX_DATA_SIZE + 1) == USBD_FAIL);
  test_primask = 1;
  assert(mini_pc_transmit_info(tx, sizeof(tx)) == USBD_OK && test_primask == 1);
  test_primask = 0;
  assert(submitted_len == sizeof(tx) && submitted != tx);
  memset(tx, 9, sizeof(tx)); assert(submitted[0] == 1 && submitted[4] == 5);
  assert(mini_pc_transmit_info(tx, sizeof(tx)) == USBD_BUSY);
  assert(submitted[0] == 1 && test_primask == 0);
  cdc.TxState = 0; hUsbDeviceHS.pClassData = NULL;
  assert(mini_pc_transmit_info(tx, sizeof(tx)) == USBD_FAIL);

  uint8_t in[600], out[600]; for (unsigned i = 0; i < sizeof(in); i++) in[i] = (uint8_t)i;
  uint32_t n = sizeof(in); assert(USBD_Interface_fops_HS.Receive(in, &n) == USBD_OK);
  assert(receive_rearms == 1 && mini_pc_rx_dropped_bytes() == 88);
  assert(mini_pc_read(out, 200) == 200 && memcmp(in, out, 200) == 0);
  n = 100; USBD_Interface_fops_HS.Receive(in, &n);
  assert(mini_pc_read(out, sizeof(out)) == 412);
  assert(memcmp(out, in + 200, 312) == 0 && memcmp(out + 312, in, 100) == 0);
  assert(mini_pc_read(out, sizeof(out)) == 0);
  /* 计数跨越 16 位回绕后仍保持 FIFO 顺序。 */
  for (unsigned i = 0; i < 1000; i++) { n = 100; USBD_Interface_fops_HS.Receive(in, &n); assert(mini_pc_read(out, sizeof(out)) == 100 && memcmp(out, in, 100) == 0); }
  puts("USB states and queue passed"); return 0;
}
