/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @brief  CAN OTA 升级工具端，完全匹配现有Bootloader协议
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "can.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>   // sprintf 所需
#include <string.h>  // memcpy 所需
#include "app_bin.h"

 /* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CAN_TOOL_ID        0x101    // 和设备端一致，靠命令字区分
#define PACKET_DATA_LEN    4        // 每包有效数据长度，和Bootloader匹配

#define FIRMWARE_TOTAL_LEN    APP_BIN_LEN
#define g_test_firmware     g_app_bin

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
uint8_t can_send_packet(uint8_t *data, uint8_t len);
uint8_t can_wait_ack(uint8_t expect_cmd, uint32_t timeout_ms);
uint32_t calc_crc32(const uint8_t *data, uint32_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
 * @brief  发送一帧CAN数据
 */
uint8_t can_send_packet(uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;

    tx_header.StdId = CAN_TOOL_ID;
    tx_header.ExtId = 0;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = len;

    if(HAL_CAN_AddTxMessage(&hcan, &tx_header, data, &tx_mailbox) != HAL_OK)
    {
        return 1;
    }

    uint32_t tick = HAL_GetTick();
    while(HAL_CAN_IsTxMessagePending(&hcan, tx_mailbox))
    {
        if(HAL_GetTick() - tick > 100) return 2;
    }
    return 0;
}

/**
 * @brief  等待指定命令字的应答
 * @param  expect_cmd: 期望的命令字（第0字节）
 * @retval 0成功，1超时
 */
uint16_t g_retry_seq = 0;   // Bootloader 重传请求里指定的期望 seq
uint8_t  g_retry_flag = 0;  // 1 = 收到 0x05 重传请求，需要跳转到 g_retry_seq；处理完清 0
uint8_t  g_already_latest = 0;  // 1 = Bootloader 回复 0x03，设备已是最新固件

uint8_t can_wait_ack(uint8_t expect_cmd, uint32_t timeout_ms)
{
    uint8_t rx_data[8];
    CAN_RxHeaderTypeDef rx_header;
    uint32_t tick = HAL_GetTick();

    while(HAL_GetTick() - tick < timeout_ms)
    {
        if(HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            // 调试：只打印非 0x04 的应答（0x04 每包一次，会刷屏）
            if(rx_data[0] != 0x04)
            {
                char dd[48];
                int dl = sprintf(dd, "[ACK] id=0x%03lX cmd=0x%02X dlc=%d\r\n",
                                 (unsigned long)rx_header.StdId, rx_data[0], (int)rx_header.DLC);
                HAL_UART_Transmit(&huart2, (uint8_t*)dd, dl, 100);
            }
            if(rx_header.StdId == CAN_TOOL_ID)
            {
                if(rx_data[0] == expect_cmd) return 0;

                /* 0x03：Bootloader 判定当前固件已是最新，无需升级（只在握手等待时接受） */
                if(rx_data[0] == 0x03 && expect_cmd == 0x02)
                {
                    g_already_latest = 1;
                    return 0;
                }

                // 收到重传请求：记录期望序号，并置跳转标志
                if(rx_data[0] == 0x05)
                {
                    g_retry_seq  = ((uint16_t)rx_data[1] << 8) | rx_data[2];
                    g_retry_flag = 1;
                }
            }
        }
    }
    return 1;
}

/**
 * @brief  标准CRC32计算，和Bootloader端对齐
 */
uint32_t calc_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFF;
    for(uint32_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for(uint8_t j = 0; j < 8; j++)
        {
            if(crc & 1)
                crc = (crc >> 1) ^ 0xEDB88320;
            else
                crc >>= 1;
        }
    }
    return ~crc;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_CAN_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */

  // CAN滤波器全通
  CAN_FilterTypeDef filter = {0};
  filter.FilterBank = 0;
  filter.FilterMode = CAN_FILTERMODE_IDMASK;
  filter.FilterScale = CAN_FILTERSCALE_32BIT;
  filter.FilterMaskIdHigh = 0;
  filter.FilterMaskIdLow = 0;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation = ENABLE;
  HAL_CAN_ConfigFilter(&hcan, &filter);
  HAL_CAN_Start(&hcan);

  // 上电提示（动态打印真实固件长度，避免与 app_bin.h 不一致）
  {
    char start_msg[64];
    int msg_len = sprintf(start_msg, "[OTA TOOL] Start, Firmware len: %d B (packets: %d)\r\n",
                          (int)FIRMWARE_TOTAL_LEN,
                          (int)((FIRMWARE_TOTAL_LEN + PACKET_DATA_LEN - 1) / PACKET_DATA_LEN));
    HAL_UART_Transmit(&huart2, (uint8_t*)start_msg, msg_len, 200);
  }

 // HAL_Delay(2000); // 等待设备端Bootloader启动

  // ==================== 第0步：让运行中的 APP 复位进 Bootloader ====================
  /* 设备正常上电会直接跑 APP（Bootloader 检测到 APP 合法就跳转），此时只发握手没人应答。
   * 先发升级命令让 APP 写 FLAG_RECEIVING 并软复位；
   * 如果设备本来就在 Bootloader 里，这一帧无人应答，1 秒后直接走握手。 */
  {
    uint8_t app_cmd = 0xAA;

    can_send_packet(&app_cmd, 1);

    if (can_wait_ack(0xBB, 1000) == 0)
    {
      uint8_t msg[] = "[OTA] App alive, reboot to bootloader...\r\n";
      HAL_UART_Transmit(&huart2, msg, sizeof(msg)-1, 200);
      HAL_Delay(3000);      /* APP 复位 0.2s + Bootloader 启动校验，留 3 秒 */
    }
    else
    {
      uint8_t msg[] = "[OTA] No app ack, bootloader assumed ready\r\n";
      HAL_UART_Transmit(&huart2, msg, sizeof(msg)-1, 200);
    }
  }

  // ==================== 第1步：握手 ====================
 // ==================== 第1步：握手（加重试，最多10次） ====================
uint8_t handshake_ok = 0;
uint8_t retry_cnt = 0;
uint8_t handshake_buf[7] = {0};
uint32_t fw_crc32 = calc_crc32(g_test_firmware, FIRMWARE_TOTAL_LEN);

g_already_latest = 0;

handshake_buf[0] = 0x01; // 命令字：升级请求
handshake_buf[1] = (FIRMWARE_TOTAL_LEN >> 24) & 0xFF;
handshake_buf[2] = (FIRMWARE_TOTAL_LEN >> 16) & 0xFF;
handshake_buf[3] = (FIRMWARE_TOTAL_LEN >> 8) & 0xFF;
handshake_buf[4] = FIRMWARE_TOTAL_LEN & 0xFF;
handshake_buf[5] = (fw_crc32 >> 8) & 0xFF;   // CRC32 低 16 位，给 Bootloader 做幂等判断
handshake_buf[6] = fw_crc32 & 0xFF;

// 循环重发握手，最多10次，每次间隔500ms
while(retry_cnt <= 20)
{
    can_send_packet(handshake_buf, 7);
    
    if(can_wait_ack(0x02, 8000) == 0)   // 擦除 W25Q 约 4~5 秒，留足余量
    {
        handshake_ok = 1;
        break;
    }
    
    retry_cnt++;
    char retry_dbg[48];
    int len = sprintf(retry_dbg, "[OTA] Handshake retry: %d\r\n", retry_cnt);
    HAL_UART_Transmit(&huart2, (uint8_t*)retry_dbg, len, 200);
}

if(!handshake_ok)
{
    uint8_t err[] = "[OTA] Handshake fail, no ack after 10 retries\r\n";
    HAL_UART_Transmit(&huart2, err, sizeof(err)-1, 200);
    while(1);
}

/* 设备已是最新固件：Bootloader 回复 0x03 后已直接跳回 APP，本次不擦不写 */
if(g_already_latest)
{
    uint8_t msg[] = "[OTA] Device already has this firmware, skip\r\n";
    HAL_UART_Transmit(&huart2, msg, sizeof(msg)-1, 200);
    while(1);
}

uint8_t hs_ok[] = "[OTA] Handshake success\r\n";
HAL_UART_Transmit(&huart2, hs_ok, sizeof(hs_ok)-1, 200);


  // ==================== 第2步：循环发数据包 ====================
  uint32_t send_cnt = 0;
  uint32_t fail_cnt = 0;
  uint32_t offset = 0;

  while(offset < FIRMWARE_TOTAL_LEN)
  {
	  // 只有收到 0x05 重传请求时才跳转；正常发送时 send_cnt 单调递增
    if(g_retry_flag)
    {
        g_retry_flag = 0;
        send_cnt = g_retry_seq;
        offset = (uint32_t)send_cnt * PACKET_DATA_LEN;
        if(offset >= FIRMWARE_TOTAL_LEN) break;
        char rb[48];
        int rl = sprintf(rb, "[OTA] Jump to seq:%d\r\n", (int)send_cnt);
        HAL_UART_Transmit(&huart2, (uint8_t*)rb, rl, 200);
    }
	
      uint8_t tx_buf[8] = {0};
      uint8_t data_len = (FIRMWARE_TOTAL_LEN - offset >= PACKET_DATA_LEN) ? 
                          PACKET_DATA_LEN : (FIRMWARE_TOTAL_LEN - offset);

      tx_buf[0] = 0x03;                // 命令字：数据包
      tx_buf[1] = (send_cnt >> 8) & 0xFF; // 包序号
      tx_buf[2] = send_cnt & 0xFF;
      tx_buf[3] = data_len;            // 数据长度
      memcpy(tx_buf + 4, g_test_firmware + offset, data_len);

      // 发一包，最多重试3次
      uint8_t retry = 0;
      uint8_t tx_ret = 1;
      while(retry < 3)
      {
          uint8_t sret = can_send_packet(tx_buf, 4 + data_len);
          if(sret != 0)
          {
              char e2[40];
              int l2 = sprintf(e2, "[OTA] tx err=%d at seq=%d\r\n", (int)sret, (int)send_cnt);
              HAL_UART_Transmit(&huart2, (uint8_t*)e2, l2, 200);
          }
          if(can_wait_ack(0x04, 1000) == 0)
          {
              tx_ret = 0;
              break;
          }
          // Bootloader 明确要求从别的 seq 开始：立刻放弃本轮重试，交给顶部跳转
          if(g_retry_flag)
          {
              tx_ret = 2;
              break;
          }
          retry++;
      }

      if(tx_ret == 0)
      {
          offset += data_len;
          send_cnt++;
      }
      else if(tx_ret == 2)
      {
          continue;   // 不记失败，回到循环顶部按 g_retry_seq 跳转
      }
            else
      {
          fail_cnt++;
          char e[48];
          int l = sprintf(e, "[OTA] Pack fail at %lu\r\n", offset);
          HAL_UART_Transmit(&huart2, (uint8_t*)e, l, 200);
          break;
      }

      // 每10包打印一次进度
      if(send_cnt % 10 == 0)
      {
          char dbg[64];
          int len = sprintf(dbg, "[OTA] Send: %d, Fail: %d\r\n", send_cnt, fail_cnt);
          HAL_UART_Transmit(&huart2, (uint8_t*)dbg, len, 200);
      }
  }
    // 有失败就终止，不要伪装成功
  if(fail_cnt > 0)
  {
      uint8_t ab[] = "[OTA] Abort: pack failed\r\n";
      HAL_UART_Transmit(&huart2, ab, sizeof(ab)-1, 200);
      while(1);
  }

  // ==================== 第3步：发结束帧+CRC ====================
  uint32_t fw_crc = calc_crc32(g_test_firmware, FIRMWARE_TOTAL_LEN);
  uint8_t end_buf[5] = {0};
  end_buf[0] = 0x06; // 命令字：升级结束
  end_buf[1] = (fw_crc >> 24) & 0xFF;
  end_buf[2] = (fw_crc >> 16) & 0xFF;
  end_buf[3] = (fw_crc >> 8) & 0xFF;
  end_buf[4] = fw_crc & 0xFF;

  can_send_packet(end_buf, 5);
  if(can_wait_ack(0x07, 1000) == 0)
  {
      uint8_t ok[] = "[OTA] Finish ack received\r\n";
      HAL_UART_Transmit(&huart2, ok, sizeof(ok)-1, 200);
  }
  else
  {
      uint8_t err[] = "[OTA] Finish fail, no end ack\r\n";
      HAL_UART_Transmit(&huart2, err, sizeof(err)-1, 200);
  }

  // 最终统计
  char result[128];
  int res_len = sprintf(result, 
      "[OTA] Total: %d packs, Fail: %d, CRC: 0x%08X\r\n",
      send_cnt, fail_cnt, fw_crc);
  HAL_UART_Transmit(&huart2, (uint8_t*)result, res_len, 200);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
