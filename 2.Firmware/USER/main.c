#include "sys.h"
#include "delay.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"

#include "led.h"
#include "BEEPER.h"
#include "oled.h"
#include "MyADC.h"
#include "multi_button.h"
#include "multi_button_user.h"

#include "u8g2.h"
#include "u8g2_Init.h"
#include "OLED_User.h"
#include "KT6368A.h"

#include "FOCuser_Inc.h"

u8g2_t u8g2; 

static KT6368A_State bluetoothState;

uint8_t KeyNum = 0;
uint8_t EncoderNum = 0;

// 控制电机转速 rad/s (圈/秒)
float target; 
float BatteryVoltage;
extern uint8_t USART6_Recive_flag;

// FOC 环暂停：切换传感器 / 重新标定期间置 1（标定需独占开环电压向量，且此时不应驱动电机）
static volatile uint8_t isFocPaused = 0;

static volatile float focLoopRateHz = 0;
static volatile float focTickRateHz = 0;
static volatile float focLoopCostUsAvg = 0;
static volatile float focLoopCostUsMax = 0;
static volatile uint32_t focTickCount = 0;

static const uint32_t kFocRateWindowUs = 200000;
static const float kFocPeriodUs = 100.0f;

// 电流限幅上限（A），取 DRV8313 的过流保护点
#define MAX_CURRENT_LIMIT 2.0f

// 任务句柄
TaskHandle_t LED0Task_Handler;
TaskHandle_t OledRefreshTask_Handler;
TaskHandle_t CommanderProcTask_Handler;
TaskHandle_t FOCLoopTask_Handler;
TaskHandle_t KeyProcTask_Handler;
TaskHandle_t BeepProcTask_Handler;

// 任务函数
void led0_task(void *pvParameters);
void OledRefresh_task(void *pvParameters);
void CommanderProc_task(void *pvParameters);
void KeyProc_task(void *pvParameters);
void BeepProc_task(void *pvParameters);
void FOCLoop_task(void *pvParameters);

// 应用函数
void Commander_Proc(void);
void Oled_Proc(void);

int main(void)
{
	// 设置系统中断优先级分组4
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

	// 初始化延时函数
	delay_init(84);

	// 初始化串口（波特率）
	USART6_Init(115200);
	USART1_Init(115200);

	// ADC外设初始化
	MyADC_Init();

	// BSP初始化
	OLED_Init();
	LED_Init();
	user_keyBSP_init();

	// u8g2图形库初始化
	u8g2Init(&u8g2);
	u8g2_SetFont(&u8g2, u8g2_font_lubBI08_tr); // 主字体 lubBI08，小号处临时切 5x8
	// u8g2_SetFont(&u8g2, u8g2_font_wqy13_t_gb2312a); // 选择字库，若内存不够就用u8g2_font_profont15_mr

	// Oled打印：正在初始化
	printf("[System] Motor init...\r\n");
	Oled_u8g2_ClearBuffer();
	Oled_u8g2_ShowUTF8(0, FONT_HEIGHT * 2.5f, "MOTOR Init...");
	Oled_u8g2_SendBuffer();

	// EasyFOC初始化
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	EasyFOC_Init();
	M1_Disable();
	// M1_Enable();
	target = 0.0f; // 开机不转，等待串口命令（S0/S1选编码器、E U使能、T设转速）

	// Oled打印：准备完毕
	printf("[System] Motor ready!\r\n");
	Oled_u8g2_ClearBuffer();
	Oled_u8g2_ShowUTF8(0, FONT_HEIGHT * 2.5f, "MOTOR Ready!!!");
	Oled_u8g2_SendBuffer();

	bluetoothState = KT6368A_Begin();
	printf("[BT] %s ble=%s spp=%s linked=%u\r\n",
		   KT6368A_StateText(bluetoothState), KT6368A_GetBleName(), KT6368A_GetSppName(), KT6368A_IsLinked());

	xTaskCreate((TaskFunction_t)led0_task, "led0_task", 64, NULL, 2, &LED0Task_Handler);
	xTaskCreate((TaskFunction_t)OledRefresh_task, "OledRefresh_task", 512, NULL, 6, &OledRefreshTask_Handler);
	xTaskCreate((TaskFunction_t)CommanderProc_task, "CommanderProc_task", 512, NULL, 6, &CommanderProcTask_Handler);
	xTaskCreate((TaskFunction_t)KeyProc_task, "KeyProc_task", 512, NULL, 6, &KeyProcTask_Handler);
	xTaskCreate((TaskFunction_t)BeepProc_task, "BeepProc_task", 512, NULL, 6, &BeepProcTask_Handler);
	xTaskCreate((TaskFunction_t)FOCLoop_task, "FOCLoop_task", 768, NULL, 8, &FOCLoopTask_Handler);

	vTaskStartScheduler(); // 开启任务调度

	while (1)
	{
		// __IntervalExecute(Oled_Proc(), 1000);

		// Commander_Proc();

		// __IntervalExecute(printf("Volt = %.2f\r\n", getBetteryVolt()), 5000);
	}
}

// 读电机状态：使能=PC14 输出，故障=PC15 输入(低有效)，蓝牙=PC8(高有效)
static void Oled_GetMotorState(uint8_t *enabled, uint8_t *fault, uint8_t *bt)
{
	*enabled = GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_14);
	*fault = (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_15) == 0);
	*bt = GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_8);
}

// 状态块：ERR 反色块 / 使能=圆角反色块 / 待机=无框只有字
static void Oled_DrawStateChip(uint8_t enabled, uint8_t fault)
{
	if (fault)
	{
		Oled_u8g2_DrawRBox(0, 1, 30, 13, 2);
		Oled_u8g2_SetDrawColor(0);
		Oled_u8g2_ShowStr(4, 11, "ERR");
		Oled_u8g2_SetDrawColor(1);
	}
	else if (enabled)
	{
		Oled_u8g2_DrawRBox(0, 1, 24, 13, 2);
		Oled_u8g2_SetDrawColor(0);
		Oled_u8g2_ShowStr(4, 11, "OK");
		Oled_u8g2_SetDrawColor(1);
	}
	else
	{
		Oled_u8g2_ShowStr(2, 11, "OK");
	}
}

static const char *Oled_CtrlStr(void)
{
	switch (controller)
	{
	case Type_angle:
		return "ANG";
	case Type_torque:
		return "TRQ";
	default:
		return "VEL";
	}
}

static const char *Oled_ModeStr(void)
{
	return (torque_controller == Type_voltage) ? "V" : "C";
}

void Oled_Proc(void)
{
	static uint8_t enabled, fault, bt;
	char buf[32];

	Oled_GetMotorState(&enabled, &fault, &bt);

	Oled_u8g2_ClearBuffer();

	// ===== 第一栏：状态 + 模式 + 供电 =====

	// OK 状态块 + 蓝牙 + 电压
	Oled_u8g2_SetFont(u8g2_font_lubBI08_tr);
	Oled_DrawStateChip(enabled, fault);

	Oled_u8g2_SetFont(u8g2_font_5x8_tr);
	sprintf(buf, "BT-Comm [%c]", bt ? '*' : ' ');
	Oled_u8g2_ShowStr(30 - 1, 9 + 2, buf);

	Oled_u8g2_SetFont(u8g2_font_lubBI08_tr);
	sprintf(buf, "%.2fV", BatteryVoltage);
	Oled_u8g2_ShowStr(127 - Oled_u8g2_Get_UTF8_ASCII_PixLen(buf), 12, buf);

	// CTRL/MODE + 电流
	Oled_u8g2_SetFont(u8g2_font_5x8_tr);
	sprintf(buf, "CL: [%s] ME: [%s]", Oled_CtrlStr(), Oled_ModeStr());
	Oled_u8g2_ShowStr(0, 26, buf);

	Oled_u8g2_SetFont(u8g2_font_lubBI08_tr);
	sprintf(buf, "%.2fA", current.q);
	Oled_u8g2_ShowStr(127 - Oled_u8g2_Get_UTF8_ASCII_PixLen(buf), 26, buf);

	// 水平分隔线（3px）
	Oled_u8g2_DrawBox(0, 29, 128, 3);

	// ===== 第二栏：PID + 实时量 =====
	Oled_u8g2_SetFont(u8g2_font_5x8_tr);

	// 电流环 P + 角度
	sprintf(buf, "Pq: %.2f     ANG: %.2f", PID_current_q.P, shaft_angle);
	Oled_u8g2_ShowStr(6, 41, buf);
	// 电流环 I + 目标值
	sprintf(buf, "Iq: %.2f    TGT: %.2f", PID_current_q.I, target);
	Oled_u8g2_ShowStr(6, 52, buf);
	// 电流限幅 + 速度
	sprintf(buf, "LIMT: %.2fA", current_limit);
	Oled_u8g2_ShowStr(6, 63, buf);
	sprintf(buf, "%.2frad/s", shaft_velocity);
	Oled_u8g2_ShowStr(73, 63, buf);

	// 两条竖线
	Oled_u8g2_DrawBox(0, 34, 2, 30);
	Oled_u8g2_DrawBox(70-5, 34, 2, 30);

	Oled_u8g2_SendBuffer();
}

void Commander_Proc(void)
{
	if (USART6_Recive_flag == 1)
	{
		USART6_Recive_flag = 0;
		switch (USART6_RX_BUF[0])
		{
		case 'H':
			printf("Hello World!\r\n");
			break;

		case 'B':
		case 'b':
			printf("[BT] %s ble=%s spp=%s linked=%u\r\n",
				   KT6368A_StateText(bluetoothState), KT6368A_GetBleName(), KT6368A_GetSppName(), KT6368A_IsLinked());
			break;

		case 'S':
			switch (USART6_RX_BUF[1])
			{
			case '0':
				target = 0;

				// 切换期间停闭环 + 保持失能：Motor_init() 会 M1_Enable()，不压住就可能切完就爆转
				isFocPaused = 1;
				M1_Disable();

				// 切换期间停闭环，TIM10 中断只在传感器初始化完成后再开
				TIM_ITConfig(TIM10, TIM_IT_Update, DISABLE);

				MagneticSensor_OptionSelect(MAGNETIC_SENSOR_AS5600); // 磁编码器选择AS5600
				MagneticSensor_Init();

				vTaskDelay(200);

				pole_pairs = 7;
				// 2804（AS5600 装配）电流环 PI
				PID_current_q.P = 0.8f;
				PID_current_q.I = 35.0f;
				PID_current_d.P = 0.8f;
				PID_current_d.I = 35.0f;
				printf("[S0] 2804 current-loop PI loaded: Iq P=%.2f I=%.1f | Id P=%.2f I=%.1f\r\n",
					   PID_current_q.P, PID_current_q.I, PID_current_d.P, PID_current_d.I);

				Motor_init();
				// 零点偏移按本装配实测固化（改过磁铁/传感器装配后需重新 S2 标定并更新）
				Motor_initFOC(1.5018f, CW);

				M1_Disable(); // 切换完成保持失能，必须显式 EU 才使能

				TIM_ClearFlag(TIM10, TIM_FLAG_Update);
				TIM_ITConfig(TIM10, TIM_IT_Update, ENABLE);
				isFocPaused = 0;

				printf("SensorChance, AS5600, Motor restart! (disabled, send EU to enable)\r\n");
				break;

			case '1':
				target = 0;

				// 同 S0：停闭环 + 保持失能
				isFocPaused = 1;
				M1_Disable();

				// AS5047P 走 SPI（约 15us），10kHz 节拍直接够用
				TIM_ITConfig(TIM10, TIM_IT_Update, DISABLE);

				MagneticSensor_OptionSelect(MAGNETIC_SENSOR_AS5047P); // 磁编码器选择AS5047P
				MagneticSensor_Init();

				vTaskDelay(200);

				pole_pairs = 11;
				// 3505（AS5047P 装配）电流环 PI，避免从 S0 切回来残留 2804 增益
				PID_current_q.P = 1.2f;
				PID_current_q.I = 75.0f;
				PID_current_d.P = 1.2f;
				PID_current_d.I = 75.0f;
				printf("[S1] 3505 current-loop PI restored: Iq P=%.2f I=%.1f | Id P=%.2f I=%.1f\r\n",
					   PID_current_q.P, PID_current_q.I, PID_current_d.P, PID_current_d.I);

				Motor_init();
				Motor_initFOC(1.3760f, CW);

				M1_Disable(); // 切换完成保持失能，必须显式 EU 才使能

				TIM_ClearFlag(TIM10, TIM_FLAG_Update);
				TIM_ITConfig(TIM10, TIM_IT_Update, ENABLE);
				isFocPaused = 0;

				printf("SensorChance, AS5047P, Motor restart! (disabled, send EU to enable)\r\n");
				break;

			case '2':
				// S2 = 现场重新标定当前电机的 sensor_direction + 电角度零点
				//（S0/S1 的硬编码标定只对当初那套装配成立，换电机/改装配后必须重标）
				target = 0;

				// 标定靠 setPhaseVoltage() 开环给固定电角度，必须停闭环，否则会被闭环输出覆盖
				isFocPaused = 1;
				M1_Disable();
				TIM_ITConfig(TIM10, TIM_IT_Update, DISABLE); // 标定全在任务里做

				// 必须先清零：Motor_initFOC() 只在两参数都非空时才赋值，否则会继续 Skip calib
				zero_electric_angle = 0;
				sensor_direction = UNKNOWN;

				printf("[S2] Calibrating: motor will be driven open-loop ~3s, keep shaft free...\r\n");
				vTaskDelay(100);

				Motor_init();
				Motor_initFOC(0, UNKNOWN); // 触发 alignSensor() 实测方向 + 零点

				M1_Disable(); // 标定完立刻失能，等显式 EU

				TIM_ClearFlag(TIM10, TIM_FLAG_Update);
				TIM_ITConfig(TIM10, TIM_IT_Update, ENABLE);
				isFocPaused = 0;

				printf("[S2] Done: sensor_direction=%s  zero_electric_angle=%.4f  pole_pairs=%d\r\n",
					   (sensor_direction == CW) ? "CW" : "CCW",
					   zero_electric_angle, (int)pole_pairs);
				printf("[S2] 10kHz FOC loop restored.\r\n");
				break;

			default:
				printf("ErrInput!\r\n");
				break;
			}
			break;

		case 'T': // T6.28
			target = atof((const char *)(USART6_RX_BUF + 1));
			printf("RX=%.2f\r\n", target);
			break;

		case 'P': // P0.5  设置速度环的P参数
			PID_velocity.P = atof((const char *)(USART6_RX_BUF + 1));
			printf("P=%.2f\r\n", PID_velocity.P);
			break;

		case 'Q': // Q3.0  设置电流环P参数（DC current / foc current 模式用，单位欧姆）
			PID_current_q.P = atof((const char *)(USART6_RX_BUF + 1));
			printf("CurrentP=%.2f\r\n", PID_current_q.P);
			break;

		case 'W': // W100  设置电流环I参数（DC current / foc current 模式用，单位欧姆/秒）
			PID_current_q.I = atof((const char *)(USART6_RX_BUF + 1));
			printf("CurrentI=%.2f\r\n", PID_current_q.I);
			break;

		case 'I': // I0.2  设置速度环的I参数
			PID_velocity.I = atof((const char *)(USART6_RX_BUF + 1));
			printf("I=%.2f\r\n", PID_velocity.I);
			break;

		case 'L': // L1.5  设置电流限幅（A）= 允许的最大力矩，上限 MAX_CURRENT_LIMIT
		{
			float lim = atof((const char *)(USART6_RX_BUF + 1));

			if (lim > MAX_CURRENT_LIMIT)
			{
				printf("Limit too high! Max %.2fA\r\n", MAX_CURRENT_LIMIT);
			}
			else if (lim <= 0.0f)
			{
				printf("Limit must be > 0!\r\n");
			}
			else
			{
				current_limit = lim;

				// 同步速度环输出限幅：PID_velocity.limit 只在 Motor_init() 快照一次，不同步则速度/位置模式下不生效
				PID_velocity.limit = (torque_controller == Type_voltage) ? voltage_limit : current_limit;

				printf("CurrentLimit=%.2fA\r\n", current_limit);
			}
		}
		break;

		case 'V': // V  读实时速度
			printf("Vel=%.2f\r\n", shaft_velocity);
			break;

		case 'F': // F  读控制环实际频率、单次执行耗时与 CPU 占用
			printf("[FOC] tick=%.1fHz loop=%.1fHz cost=%.1fus max=%.1fus load=%.0f%% paused=%d\r\n",
				   focTickRateHz, focLoopRateHz, focLoopCostUsAvg, focLoopCostUsMax,
				   focLoopCostUsAvg * 100.0f / kFocPeriodUs, isFocPaused);
			break;

		case 'A': // A  读绝对角度
			printf("Ang=%.2f\r\n", shaft_angle);
			break;

		case 'C': // C  只读电流采样（不碰闭环），用于标定符号/偏移/增益
		{
			unsigned short rawA = analogRead(ADC_SENSE_A);
			unsigned short rawB = analogRead(ADC_SENSE_B);
			PhaseCurrent_s pc = getPhaseCurrents();
			DQCurrent_s dq = getFOCCurrents(electrical_angle);
			printf("[C] rawA=%d rawB=%d | ia=%.3f ib=%.3f | theta=%.2f Id=%.3f Iq=%.3f\r\n",
				   rawA, rawB, pc.a, pc.b, electrical_angle, dq.d, dq.q);
		}
		break;

		case 'E': // E 电机使能，U -> PowerUP使能 / D -> PowerDown失能
			switch (USART6_RX_BUF[1])
			{
			case 'U':
				// 使能后进入位置闭环并守住当前位置（target=shaft_angle），不会转向绝对 0 度
				controller = Type_angle;
				target = shaft_angle;
				M1_Enable();
				printf("PowerUP, AngleMODE!\r\n");
				break;

			case 'D':
				target = 0;
				controller = Type_angle;
				M1_Disable();
				printf("PowerDOWN!\r\n");
				break;

			default:
				printf("ErrInput!\r\n");
				break;
			}
			break;

		case 'M': // M 电机运行模式，A -> 角度闭环 / V -> 速度闭环 / T -> 力矩闭环
			switch (USART6_RX_BUF[1])
			{
			case 'A':
				target = shaft_angle; // 进入角度闭环时以当前位置为目标，避免跳到绝对角度
				controller = Type_angle;
				printf("Mode = Angle!\r\n");

				break;

			case 'V':
				target = 0;
				controller = Type_velocity;
				printf("Mode = Velocity!\r\n");
				break;

			case 'T':
				target = 0;
				controller = Type_torque;
				printf("Mode = Torque!\r\n");
				break;

			default:
				printf("Mode = ErrInput!\r\n");
				break;
			}
			break;

		case 'N': // N 切换力矩控制方式，V -> 电压模式 / C -> DC current / F -> FOC current
			switch (USART6_RX_BUF[1])
			{
			case 'V':
				target = 0;
				torque_controller = Type_voltage;
				printf("TorqueCtrl = Voltage!\r\n");
				break;

			case 'C':
				target = 0;
				torque_controller = Type_dc_current;
				printf("TorqueCtrl = DC current!\r\n");
				break;

			case 'F':
				target = 0;
				torque_controller = Type_foc_current;
				printf("TorqueCtrl = FOC current!\r\n");
				break;

			default:
				printf("ErrInput!\r\n");
				break;
			}
			break;
		}
		// memset(USART6_RX_BUF, 0, 32); // USART2_BUFFER_SIZE //清空接收数组,长度覆盖接收的字节数即可

		for (int i = 0; i < 32; i++)
		{
			USART6_RX_BUF[i] = '\0';
		}
		USART6_RX_STA = 0;
	}
}

// LED0任务函数
void led0_task(void *pvParameters)
{
	while (1)
	{
		LED0 = ~LED0;

		// printf("FreeRTOS is working!\r\n");

		vTaskDelay(500);
	}
}

// Oled刷新任务函数
void OledRefresh_task(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();
	BatteryVoltage = getBetteryVolt() * 6.0f; // 上电先读一次，避免首屏显示 0V

	while (1)
	{
		Oled_Proc();

		__IntervalExecute(BatteryVoltage = getBetteryVolt() * 6.0f, 5000);

		__IntervalExecute(printf("[System] Voltage = %.2f\r\n", BatteryVoltage), 5000);

		// every Oled refersh task need at least 200ms delay otherwise cannot control motor normally
		vTaskDelayUntil(&xLastWakeTime, 1000);
	}
}

// 命令发布任务函数
void CommanderProc_task(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();

	while (1)
	{
		Commander_Proc();


		vTaskDelayUntil(&xLastWakeTime, 20);
	}
}

// 按键处理任务函数
void KeyProc_task(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();

	while (1)
	{
		button_ticks();

		vTaskDelayUntil(&xLastWakeTime, 5);
	}
}

// 蜂鸣器处理任务函数
void BeepProc_task(void *pvParameters)
{
	TickType_t xLastWakeTime = xTaskGetTickCount();

	Beeper_Init();
	Beeper_Perform(BEEPER_TRITONE);

	while (1)
	{
		Beeper_Proc();

		vTaskDelayUntil(&xLastWakeTime, 10);
	}
}

void FOCLoop_task(void *pvParameters)
{
	TIM_ClearFlag(TIM10, TIM_FLAG_Update);
	TIM_ITConfig(TIM10, TIM_IT_Update, ENABLE);

	uint32_t windowTicks = 0;
	uint32_t tickBase = 0;
	uint32_t cycleSum = 0;
	uint32_t cycleMax = 0;
	uint32_t windowStartUs = _micros();

	while (1)
	{
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

		if (isFocPaused)
			continue;

		const uint32_t cycleStart = DWT->CYCCNT;
		move(target);
		loopFOC();
		const uint32_t cycleUsed = DWT->CYCCNT - cycleStart;

		cycleSum += cycleUsed;
		if (cycleUsed > cycleMax)
			cycleMax = cycleUsed;

		windowTicks++;

		const uint32_t tickNow = focTickCount;
		const uint32_t elapsedUs = _micros() - windowStartUs;

		if (elapsedUs >= kFocRateWindowUs)
		{
			const float coreCyclesPerUs = (float)SystemCoreClock * 1e-6f;
			focLoopRateHz = (float)windowTicks * 1000000.0f / (float)elapsedUs;
			focTickRateHz = (float)(tickNow - tickBase) * 1000000.0f / (float)elapsedUs;
			focLoopCostUsAvg = (float)cycleSum / ((float)windowTicks * coreCyclesPerUs);
			focLoopCostUsMax = (float)cycleMax / coreCyclesPerUs;
			windowTicks = 0;
			cycleSum = 0;
			cycleMax = 0;
			tickBase = tickNow;
			windowStartUs += elapsedUs;
		}
	}
}

void TIM1_UP_TIM10_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM10, TIM_IT_Update) == SET)
	{
		TIM_ClearITPendingBit(TIM10, TIM_IT_Update);

		BaseType_t isTaskWoken = pdFALSE;
		focTickCount++;
		vTaskNotifyGiveFromISR(FOCLoopTask_Handler, &isTaskWoken);
		portYIELD_FROM_ISR(isTaskWoken);
	}
}
