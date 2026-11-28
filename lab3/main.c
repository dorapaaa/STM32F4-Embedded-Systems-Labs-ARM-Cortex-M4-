#include <platform.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <uart.h>
#include "queue.h"
#include "leds.h"
#include "gpio.h"
#include "bmp280.h"
#include "i2c.h"

// --------------------- DEFINITIONS ---------------------
#define RX_QUEUE_SIZE          128U
#define BUTTON_DEBOUNCE_MS     500U
#define ACTIVE_PRINT_MS        1000U
#define ACTIVE_LED_MS          250U
#define ECO_PRINT_MS           5000U
#define ECO_LED_MS             2000U
#define PRESSURE_BUFFER_SIZE   10U

#define MSG_PRINT_TELEMETRY    (1U << 0)
#define MSG_PRINT_STATUS       (1U << 1)
#define MSG_ALARM_TRIGGERED    (1U << 2)
#define MSG_ALARM_CLEARED      (1U << 3)
#define MSG_CALIBRATED         (1U << 4)
#define MSG_FILTER_TOGGLED     (1U << 5)
#define MSG_MODE_TOGGLED       (1U << 6)

#define USER_BUTTON            PC_13
#define EXT_BUTTON             PA_4
#define EXT_LED_PIN            PA_8

#define TEMP_THRESHOLD_C              35.0f
#define PRESSURE_DROP_P0_THRESHOLD    10.0f
#define PRESSURE_HISTORY_THRESHOLD     5.0f

// ---------------------- VARIABLES ----------------------
typedef enum 
{
    SYS_ACTIVE = 0,
    SYS_ECO,
    SYS_ALARM
} SystemState;

static volatile SystemState sys_state = SYS_ACTIVE;
static volatile SystemState previous_state = SYS_ACTIVE;

static BMP280_Handle bmp;
static Queue rx_queue;
static volatile uint32_t ms_ticks = 0;
static volatile uint32_t pending_msgs = 0;
static volatile uint8_t rx_event = 0;

static uint32_t last_telemetry_ms = 0;
static uint32_t last_led_ms = 0;
static volatile uint32_t last_user_button_ms = 0;
static volatile uint32_t last_ext_button_ms = 0;
static uint8_t board_led_state = 0;

static float p0_reference = 1013.25f;
static float pressure_buffer[PRESSURE_BUFFER_SIZE] = {0};
static uint8_t buffer_idx = 0;
static uint8_t iir_filter_on = 0;

// --------------------- LED CONTROL ---------------------
static void external_led_set(uint8_t state) 
{
    gpio_set(EXT_LED_PIN, state);
}

static void board_led_set(uint8_t state) 
{
    leds_set(state, 0, 0);
}

// ------------------- BUTTON HANDLERS -------------------
static void unified_button_callback(int status) 
{
    if ((GPIOA->IDR & (1 << 4)) != 0) 
		{
        pending_msgs |= MSG_MODE_TOGGLED;
    } 
		else 
		{
        pending_msgs |= MSG_CALIBRATED;
    } 
}

void ext_button_interrupt_init(void) 
{
    gpio_set_mode(EXT_BUTTON, PullDown);
    gpio_set_trigger(EXT_BUTTON, Rising);
    gpio_set_callback(EXT_BUTTON, unified_button_callback);
}

void user_button_interrupt_init(void) 
{
    gpio_set_mode(USER_BUTTON, PullDown);
    gpio_set_trigger(USER_BUTTON, Rising);
    gpio_set_callback(USER_BUTTON, unified_button_callback);
} 

static int8_t bmp280_i2c_write_adapter(uint8_t dev_addr, const uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0u))
    {
        return -1;
    }

    return i2c_write((uint8_t)(dev_addr << 1), (uint8_t *)data, (int)len);
}

static int8_t bmp280_i2c_read_adapter(uint8_t dev_addr, uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0u))
    {
        return -1;
    }

    return i2c_read((uint8_t)(dev_addr << 1), data, (int)len);
}

static void Delay_ms(uint32_t ms)
{
    uint32_t start = ms_ticks;

    while ((ms_ticks - start) < ms)
    {
    }
}


void bmp280_app_init(void)
{
    BMP280_Config cfg;
    BMP280_Status status;

    cfg.bus = BMP280_BUS_I2C;
    cfg.i2c_addr = BMP280_I2C_ADDR_PRIM;      /* 0x76, SDO/SDD -> GND */

    cfg.i2c_read = bmp280_i2c_read_adapter;
    cfg.i2c_write = bmp280_i2c_write_adapter;

    cfg.spi_transfer = 0;
    cfg.spi_cs_low = 0;
    cfg.spi_cs_high = 0;

    cfg.delay_ms = Delay_ms;

    status = bmp280_init(&bmp, &cfg);

    if (status != BMP280_OK)
    {
        /*
         * Try address 0x77 in case SDO/SDD is tied to 3V3.
         */
        cfg.i2c_addr = BMP280_I2C_ADDR_SEC;
        status = bmp280_init(&bmp, &cfg);
    }

    if (status != BMP280_OK)
    {
        while (1)
        {
				 char buf[128];
         sprintf(buf, "I2C not properly configured: %d\r\n", status);
				 uart_print(buf);
						Delay_ms(5000u);
        }
    }

    bmp280_set_active_mode(&bmp);
}

// ------------------ SUPPORT FUNCTIONS ------------------
static uint8_t elapsed(uint32_t start, uint32_t period_ms) 
{
    return ((uint32_t)(ms_ticks - start) >= period_ms);
}

float calculate_altitude(float pressure, float p0) 
{
    if (p0 == 0.0f) 
		{
        return 0.0f; 
    }
    float exponent = 1.0f / 5.255f;
    return 44330.0f * (1.0f - powf(pressure / p0, exponent));
}

void update_pressure_buffer(float new_pressure) 
{
    pressure_buffer[buffer_idx] = new_pressure;
    buffer_idx++;
    if (buffer_idx >= PRESSURE_BUFFER_SIZE) 
		{
        buffer_idx = 0;
    }
}

void check_alarms(float temp, float pressure) 
{
    if (sys_state == SYS_ALARM) 
		{
        return; 
    }

    uint8_t alarm_triggered = 0; 

    /* Rule 1 */
    if (temp > TEMP_THRESHOLD_C) 
		{
        alarm_triggered = 1;
    }

    /* Rule 2 */
    if ((p0_reference - pressure) > PRESSURE_DROP_P0_THRESHOLD) 
		{
        alarm_triggered = 1;
    }

    /* Rule 3 */
		float oldest_pressure = 0.0f;
    
    if (sys_state == SYS_ACTIVE) 
		{
        oldest_pressure = pressure_buffer[buffer_idx];
    } 
		else if (sys_state == SYS_ECO) 
		{
        int target_idx = (buffer_idx - 2 + PRESSURE_BUFFER_SIZE) % PRESSURE_BUFFER_SIZE;
        oldest_pressure = pressure_buffer[target_idx];
    }
		
    if (oldest_pressure != 0.0f) 
		{
        if ((oldest_pressure - pressure) > PRESSURE_HISTORY_THRESHOLD) 
				{
            alarm_triggered = 1;
        }
    }

    if (alarm_triggered == 1) 
		{
		    previous_state = sys_state;
        sys_state = SYS_ALARM;                   
        pending_msgs |= MSG_ALARM_TRIGGERED;    
    }
}

// -------------------- UART HANDLING --------------------
static void handle_rx_char(uint8_t c) 
{
    if (c == 'f') 
		{
		    iir_filter_on = !iir_filter_on;
        pending_msgs |= MSG_FILTER_TOGGLED;
    } 
    else if (c == 'c') 
		{
        if (sys_state == SYS_ALARM) 
				{
            pending_msgs |= MSG_ALARM_CLEARED;
        }
    } 
    else if (c == 's') 
		{
        pending_msgs |= MSG_PRINT_STATUS;
    }
}

static void process_rx_queue(void) 
{
    uint8_t c;
    rx_event = 0;
    while (queue_dequeue(&rx_queue, &c)) 
		{
        handle_rx_char(c);
    }
}

void print_status_report(void) 
{
    char buf[128]; 
    
    uart_print("\r\nSTATUS REPORT\r\n");

    if (sys_state == SYS_ACTIVE) 
		{
        uart_print("-Mode: ACTIVE\r\n");
    } 
		else if (sys_state == SYS_ECO) 
		{
        uart_print("-Mode: ECO\r\n");
    } 
		else if (sys_state == SYS_ALARM) 
		{
        uart_print("-Mode: ALARM\r\n");
    }

    if (iir_filter_on) 
		{
        uart_print("-IIR Filter: ON\r\n");
    } 
		else 
		{
        uart_print("-IIR Filter: OFF\r\n");
    }

    sprintf(buf, "-Ground Pressure(P0): %.2f hPa\r\n", p0_reference);
    uart_print(buf);

    uart_print("-Last 10 Pressure Measurements (from oldest to newest):\r\n");
    int print_count = 1; 

    for (int i = 0; i < PRESSURE_BUFFER_SIZE; i++) 
		{
        int index = (buffer_idx + i) % PRESSURE_BUFFER_SIZE; 
        
        if (pressure_buffer[index] != 0.0f) 
				{
            sprintf(buf, " %d: %.2f hPa\r\n", print_count, pressure_buffer[index]);
            uart_print(buf);
            print_count++;
        }
    } 
}

// ------------------ TELEMETRY HANDLING -----------------
static void process_pending_messages(void) 
{
    uint32_t flags;

    __disable_irq();
    flags = pending_msgs;
    pending_msgs = 0;
    __enable_irq();

    /* Telemetry Print */
    if (flags & MSG_PRINT_TELEMETRY) 
		{
        float current_temp;       /* bmp280_get_temperature() */
        float current_pressure; /* bmp280_get_pressure() */
				
				bmp280_read(&bmp, &current_temp, &current_pressure);
        check_alarms(current_temp, current_pressure);
        update_pressure_buffer(current_pressure);
        
        float altitude = calculate_altitude(current_pressure, p0_reference);
        
        char buf[128];
        sprintf(buf, "\r\n[DATA] Temperature: %.2f C | Pressure: %.2f hPa | Altitude: %.2f m\r\n", current_temp, current_pressure, altitude);
        uart_print(buf);
    }

    /* Status Report */
    if (flags & MSG_PRINT_STATUS) 
		{
        print_status_report();
    }

    /* Alarms */
    if (flags & MSG_ALARM_TRIGGERED) 
		{
        external_led_set(1); 
        uart_print("\r\n[ALERT] Extreme Conditions Detected!\r\n");
    }
		
    if (flags & MSG_ALARM_CLEARED) 
		{
		    sys_state = previous_state;
        external_led_set(0); 
        uart_print("\r\n[INFO] Alarm Cleared. Resuming Normal Operation...\r\n");
				
				if (sys_state == SYS_ECO) 
				{
            bmp280_set_eco_mode(&bmp);
        } 
				else 
				{
            bmp280_set_active_mode(&bmp);
        }
    }

    /* Button Actions (Debounced) */
    if (flags & MSG_CALIBRATED) 
		{
        if (sys_state != SYS_ALARM && elapsed(last_user_button_ms, BUTTON_DEBOUNCE_MS)) 
				{
            last_user_button_ms = ms_ticks;
            int last_idx = (buffer_idx == 0) ? (PRESSURE_BUFFER_SIZE-1) : (buffer_idx - 1);
            if (pressure_buffer[last_idx] != 0.0f) 
						{
                p0_reference = pressure_buffer[last_idx];
                uart_print("\r\n[INFO] Ground Pressure Calibrated.\r\n");
            }
        }
    }

    if (flags & MSG_MODE_TOGGLED) 
		{
        if (sys_state != SYS_ALARM && elapsed(last_ext_button_ms, BUTTON_DEBOUNCE_MS)) 
				{
            last_ext_button_ms = ms_ticks;
            if (sys_state == SYS_ACTIVE) 
						{
                sys_state = SYS_ECO;
                uart_print("\r\n[INFO] Switched to ECO Mode.\r\n");
								bmp280_set_eco_mode(&bmp);
            } 
						else if (sys_state == SYS_ECO) 
						{
                sys_state = SYS_ACTIVE;
                uart_print("\r\n[INFO] Switched to ACTIVE Mode.\r\n");
								bmp280_set_active_mode(&bmp);
            }
        }
    }

    if (flags & MSG_FILTER_TOGGLED) 
		{
		    if(sys_state != SYS_ALARM) 
				{
					 bmp280_set_iir_filter(&bmp, iir_filter_on ? 1 : 0);
					 char buf[64];
					 sprintf(buf, "\r\n[INFO] IIR Filter is now: %s\r\n", iir_filter_on ? "ON" : "OFF");
					 uart_print(buf);
				}
				else
				{
           iir_filter_on = !iir_filter_on; 
					 uart_print("\r\n[WARNING] Can't toggle IIR Filter during ALARM!\r\n");
				}
				
    }
}

// --------------------- INTERRUPTS ----------------------
void uart_rx_isr(uint8_t rx) 
{
    queue_enqueue(&rx_queue, rx);
    rx_event = 1;
}

static void service_timers_tick(void) 
{
    uint32_t telemetry_interval;
    uint32_t led_interval;

    if (sys_state == SYS_ALARM) 
		{
		    board_led_set(0);
				
        if (elapsed(last_telemetry_ms, 1000U)) 
				{ 
            pending_msgs |= MSG_ALARM_TRIGGERED;
            last_telemetry_ms = ms_ticks;
        }
        return; 
    }
    if (sys_state == SYS_ACTIVE) 
		{
        telemetry_interval = ACTIVE_PRINT_MS;
        led_interval = ACTIVE_LED_MS;
    } else 
		{
        telemetry_interval = ECO_PRINT_MS;
        led_interval = ECO_LED_MS;
    } 

    if (elapsed(last_telemetry_ms, telemetry_interval)) 
		{
        pending_msgs |= MSG_PRINT_TELEMETRY; 
        last_telemetry_ms = ms_ticks;        
    }

    if (elapsed(last_led_ms, led_interval)) 
		{
        board_led_state = !board_led_state;  
        board_led_set(board_led_state);
        last_led_ms = ms_ticks;              
    }
}

void SysTick_Handler(void) 
{
    ms_ticks++;
    service_timers_tick();
}

// ------------------------ MAIN -------------------------
int main(void) {
    /* 1. Initializations */
    queue_init(&rx_queue, RX_QUEUE_SIZE);
    
    uart_init(9600);
    uart_set_rx_callback(uart_rx_isr);
    uart_enable();
    
    SysTick_Config(SystemCoreClock / 1000U); 
		
		leds_init();
		gpio_set_mode(PA_8, Output); 
		 
    i2c_init();
		bmp280_app_init();
		
		ext_button_interrupt_init();
		user_button_interrupt_init();
		

    __enable_irq();

    uart_print("\r\nTelemetry System Initialized.\r\n");
    uart_print("\r\nType: 's' for Status Report, 'f' for IIR Filter Toggle, 'c' to Clear Alarms.\r\n");

    /* 2. Main Loop */
    while (1) {
        __WFI(); 

        if (rx_event) 
				{
            process_rx_queue();
        }
        if (pending_msgs) 
				{
            process_pending_messages();
        }
    }
}