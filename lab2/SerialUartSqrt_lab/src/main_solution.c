#include <platform.h>
#include <stdint.h>
#include <string.h>
#include <uart.h>
#include "leds.h"
#include "queue.h"


#define RX_QUEUE_SIZE          128U
#define CMD_MAX_LEN            32U
#define PROFILE_MAX_LEN        32U

#define INPUT_TIMEOUT_MS       4000U
#define UNLOCK_TIMEOUT_MS      5000U
#define PROFILE_STEP_MS        2000U
#define BUTTON_DEBOUNCE_MS      200U

#define PRIO_ESTOP             0U
#define PRIO_TIMER             1U
#define PRIO_UART              3U

#define MSG_INPUT_TIMEOUT      (1U << 0)
#define MSG_PROFILE_DONE       (1U << 1)
#define MSG_LOCKED             (1U << 2)
#define MSG_OVERRIDE           (1U << 3)
#define MSG_UNLOCKED           (1U << 4)
#define MSG_UNLOCK_TIMEOUT     (1U << 5)
#define MSG_INVALID_PROFILE    (1U << 6)
#define MSG_OVERFLOW           (1U << 7)
#define MSG_HALTED             (1U << 8)

/* NUCLEO-F401RE/F411RE: B1 USER button is on PC13 and is active-low. */
#define BUTTON_PIN             13U
#define BUTTON_EXTI_LINE       (1U << BUTTON_PIN)

#ifndef RCC_AHB1ENR_GPIOCEN
#define RCC_AHB1ENR_GPIOCEN    (1U << 2)
#endif
#ifndef RCC_APB2ENR_SYSCFGEN
#define RCC_APB2ENR_SYSCFGEN   (1U << 14)
#endif

typedef enum {
    SYS_IDLE = 0,
    SYS_RUNNING,
    SYS_HALTED,
    SYS_UNLOCK_WAIT
} SystemState;

static Queue rx_queue;

static volatile uint32_t ms_ticks = 0;
static volatile uint32_t pending_msgs = 0;
static volatile uint8_t rx_event = 0;

static volatile SystemState sys_state = SYS_IDLE;

static char cmd_buf[CMD_MAX_LEN + 1];
static volatile uint32_t cmd_len = 0;
static volatile uint8_t cmd_active = 0;
static volatile uint32_t last_cmd_ms = 0;

static char profile[PROFILE_MAX_LEN + 1];
static volatile uint32_t profile_len = 0;
static volatile uint32_t profile_pos = 0;
static volatile uint8_t profile_loop = 0;
static volatile uint32_t step_elapsed_ms = 0;
static volatile uint32_t blink_elapsed_ms = 0;
static volatile uint8_t led_state = 0;
static volatile uint32_t current_toggle_ms = 0;
static const uint16_t toggle_ms_lut[10] = {
    0U, 500U, 250U, 167U, 125U, 100U, 84U, 72U, 63U, 56U
};

static volatile uint32_t unlock_start_ms = 0;
static volatile uint32_t last_button_ms = 0;
static volatile uint8_t locked_rx_reported = 0;
static volatile uint8_t ignore_next_lf = 0;

static uint8_t elapsed(uint32_t start, uint32_t period_ms)
{
    return ((uint32_t)(ms_ticks - start) >= period_ms);
}

static void led_warning(uint8_t on)
{
    /* Use the red LED as the warning LED. */
    leds_set(on ? 1 : 0, 0, 0);
}

static void reset_input(void)
{
    cmd_len = 0;
    cmd_buf[0] = '\0';
    cmd_active = 0;
}

static void stop_profile(void)
{
    profile_len = 0;
    profile_pos = 0;
    profile_loop = 0;
    step_elapsed_ms = 0;
    blink_elapsed_ms = 0;
    led_state = 0;
    led_warning(0);
}

static uint8_t is_profile_char(uint8_t c)
{
    return ((c >= '0' && c <= '9') || c == '-');
}

static void start_current_digit(void)
{
    uint8_t c;

    step_elapsed_ms = 0;
    blink_elapsed_ms = 0;
    led_state = 0;
    if (profile_len == 0) {
        sys_state = SYS_IDLE;
        led_warning(0);
        return;
    }

    c = (uint8_t)profile[profile_pos];
    if (c == '0') {
        led_warning(0);
        current_toggle_ms = 0;
    } else {
        led_state = 1;
        led_warning(1);
        current_toggle_ms = toggle_ms_lut[c - '0'];
    }
}

static void start_profile(const char *src, uint32_t len, uint8_t loop)
{
    uint32_t i;

    if (len > PROFILE_MAX_LEN) {
        len = PROFILE_MAX_LEN;
    }

    for (i = 0; i < len; i++) {
        profile[i] = src[i];
    }
    profile[len] = '\0';

    profile_len = len;
    profile_pos = 0;
    profile_loop = loop;
    sys_state = SYS_RUNNING;
    start_current_digit();
}

static void finish_profile_command(void)
{
    uint32_t i;
    uint32_t len;
    uint8_t loop;

    len = cmd_len;
    loop = 0;

    if (len == 0) {
        reset_input();
        return;
    }

    if (cmd_buf[len - 1] == '-') {
        loop = 1;
        len--;
    }

    if (len == 0 || len > PROFILE_MAX_LEN) {
        pending_msgs |= MSG_INVALID_PROFILE;
        reset_input();
        return;
    }

    for (i = 0; i < len; i++) {
        if (cmd_buf[i] < '0' || cmd_buf[i] > '9') {
            pending_msgs |= MSG_INVALID_PROFILE;
            reset_input();
            return;
        }
    }

    start_profile(cmd_buf, len, loop);
    reset_input();
}

static void enter_halt(void)
{
    sys_state = SYS_HALTED;
    reset_input();
    stop_profile();
    led_warning(1);              /* E-Stop: LED steadily ON */
    locked_rx_reported = 0;
    pending_msgs |= MSG_HALTED;
}

static void request_unlock(void)
{
    sys_state = SYS_UNLOCK_WAIT;
    reset_input();
    stop_profile();
    led_warning(1);              /* stays ON until UNLOCK is accepted */
    unlock_start_ms = ms_ticks;
    locked_rx_reported = 0;
    pending_msgs |= MSG_OVERRIDE;
}

static void unlock_system(void)
{
    sys_state = SYS_IDLE;
    reset_input();
    stop_profile();
    led_warning(0);
    pending_msgs |= MSG_UNLOCKED;
}

static void handle_enter(void)
{
    if (sys_state == SYS_UNLOCK_WAIT) {
        cmd_buf[cmd_len] = '\0';
        if (strcmp(cmd_buf, "UNLOCK") == 0) {
            unlock_system();
        } else {
            reset_input();
            pending_msgs |= MSG_LOCKED;
        }
        return;
    }

    if (sys_state == SYS_HALTED) {
        reset_input();
        pending_msgs |= MSG_LOCKED;
        return;
    }

    finish_profile_command();
}

static void handle_rx_char(uint8_t c)
{
    if (c == '\r') {
        ignore_next_lf = 1;
        handle_enter();
        return;
    }
    if (c == '\n') {
        if (ignore_next_lf) {
            ignore_next_lf = 0;
            return;
        }
        handle_enter();
        return;
    }
    ignore_next_lf = 0;

    if (sys_state == SYS_HALTED) {
        if (!locked_rx_reported) {
            pending_msgs |= MSG_LOCKED;
            locked_rx_reported = 1;
        }
        return;
    }

    if (c == 0x08 || c == 0x7F) {       /* Backspace/Delete */
        if (cmd_len > 0) {
            cmd_len--;
            cmd_buf[cmd_len] = '\0';
            last_cmd_ms = ms_ticks;
        }
        return;
    }

    if (sys_state != SYS_UNLOCK_WAIT && !is_profile_char(c)) {
        reset_input();
        pending_msgs |= MSG_INVALID_PROFILE;
        return;
    }

    if (cmd_len >= CMD_MAX_LEN) {
        reset_input();
        pending_msgs |= MSG_OVERFLOW;
        return;
    }

    cmd_buf[cmd_len++] = (char)c;
    cmd_buf[cmd_len] = '\0';
    cmd_active = 1;
    last_cmd_ms = ms_ticks;
}

static void advance_profile_digit(void)
{
    if (profile_len == 0) {
        sys_state = SYS_IDLE;
        led_warning(0);
        return;
    }

    profile_pos++;
    if (profile_pos >= profile_len) {
        if (profile_loop) {
            profile_pos = 0;
        } else {
            sys_state = SYS_IDLE;
            stop_profile();
            pending_msgs |= MSG_PROFILE_DONE;
            return;
        }
    }

    start_current_digit();
}

static void service_profile_tick(void)
{
    uint8_t digit;

    if (sys_state != SYS_RUNNING || profile_len == 0) {
        return;
    }

    digit = (uint8_t)profile[profile_pos];
    step_elapsed_ms++;

    if (digit == '0') {
        led_warning(0);
    } else {
        blink_elapsed_ms++;
        if (blink_elapsed_ms >= current_toggle_ms) {
            blink_elapsed_ms = 0;
            led_state = !led_state;
            led_warning(led_state);
        }
    }

    if (step_elapsed_ms >= PROFILE_STEP_MS) {
        advance_profile_digit();
    }
}

static void service_timeouts_tick(void)
{
    if ((sys_state == SYS_IDLE || sys_state == SYS_RUNNING) && cmd_active) {
        if (elapsed(last_cmd_ms, INPUT_TIMEOUT_MS)) {
            reset_input();
            pending_msgs |= MSG_INPUT_TIMEOUT;
        }
    }

    if (sys_state == SYS_UNLOCK_WAIT) {
        if (elapsed(unlock_start_ms, UNLOCK_TIMEOUT_MS)) {
            reset_input();
            sys_state = SYS_HALTED;
            led_warning(1);
            pending_msgs |= MSG_UNLOCK_TIMEOUT;
        }
    }
}

static void process_rx_queue(void)
{
    uint8_t c;

    rx_event = 0;
    while (queue_dequeue(&rx_queue, &c)) {
        handle_rx_char(c);
    }
}

static void print_pending_messages(void)
{
    uint32_t flags;

    __disable_irq();
    flags = pending_msgs;
    pending_msgs = 0;
    __enable_irq();

    if (flags & MSG_HALTED) {
        uart_print("\r\n[HALT] E-STOP ACTIVE\r\n");
    }
    if (flags & MSG_INPUT_TIMEOUT) {
        uart_print("\r\n[ERROR] INPUT TIMEOUT - command cancelled\r\n");
    }
    if (flags & MSG_INVALID_PROFILE) {
        uart_print("\r\n[ERROR] INVALID PROFILE\r\n");
    }
    if (flags & MSG_OVERFLOW) {
        uart_print("\r\n[ERROR] BUFFER OVERFLOW\r\n");
    }
    if (flags & MSG_PROFILE_DONE) {
        uart_print("\r\n[OK] PROFILE FINISHED\r\n");
    }
    if (flags & MSG_LOCKED) {
        uart_print("\r\n[ERROR] SYSTEM LOCKED\r\n");
    }
    if (flags & MSG_OVERRIDE) {
        uart_print("\r\nOverride requested. Awaiting password...\r\n");
    }
    if (flags & MSG_UNLOCKED) {
        uart_print("\r\n[OK] SYSTEM UNLOCKED\r\n");
    }
    if (flags & MSG_UNLOCK_TIMEOUT) {
        uart_print("\r\n[ERROR] UNLOCK TIMEOUT - SYSTEM LOCKED\r\n");
    }
}

void uart_rx_isr(uint8_t rx)
{
    queue_enqueue(&rx_queue, rx);
    rx_event = 1;
}

/* NOTE: We implemented our own SysTick_Handler here to manage the ms_ticks variable for our 
non-blocking elapsed() logic. To avoid "Multiple Definition" compilation errors, the provided timer.c 
was removed from the project. */
void SysTick_Handler(void)
{
    ms_ticks++;
    service_timeouts_tick();
    service_profile_tick();
}

/* NOTE: We implemented our own EXTI15_10_IRQHandler here for direct control over the hardware, 
debounce logic, and state transitions. To avoid a "Multiple Definition" compilation error, we 
commented out the default ISR in the provided gpio.c file. */
void EXTI15_10_IRQHandler(void)
{
    if (EXTI->PR & BUTTON_EXTI_LINE) {
        EXTI->PR = BUTTON_EXTI_LINE;           /* clear pending bit */

        if (!elapsed(last_button_ms, BUTTON_DEBOUNCE_MS)) {
            return;
        }
        last_button_ms = ms_ticks;

        if (sys_state == SYS_HALTED || sys_state == SYS_UNLOCK_WAIT) {
            request_unlock();
        } else {
            enter_halt();
        }
    }
}

static void init_button_exti(void)
{
    /* PC13 input */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;

    GPIOC->MODER &= ~(3U << (BUTTON_PIN * 2U));
    GPIOC->PUPDR &= ~(3U << (BUTTON_PIN * 2U));

    /* EXTI13 is mapped through SYSCFG_EXTICR4 bits [7:4]. Port C = 0b0010. */
    SYSCFG->EXTICR[3] &= ~(0xFU << 4U);
    SYSCFG->EXTICR[3] |=  (0x2U << 4U);

    EXTI->IMR  |= BUTTON_EXTI_LINE;
    EXTI->FTSR |= BUTTON_EXTI_LINE;            /* falling edge: active-low button */
    EXTI->RTSR &= ~BUTTON_EXTI_LINE;
    EXTI->PR    = BUTTON_EXTI_LINE;

    NVIC_SetPriority(EXTI15_10_IRQn, PRIO_ESTOP);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

static void init_priorities(void)
{
    NVIC_SetPriority(SysTick_IRQn, PRIO_TIMER);

    /* NUCLEO ST-LINK virtual COM port normally uses USART2. */
    NVIC_SetPriority(USART2_IRQn, PRIO_UART);
}

int main(void)
{
    queue_init(&rx_queue, RX_QUEUE_SIZE);

    leds_init();
    led_warning(0);

    uart_init(9600);
    uart_set_rx_callback(uart_rx_isr);
    uart_enable();

    SysTick_Config(SystemCoreClock / 1000U);  /* 1 ms non-blocking */
    init_priorities();
    init_button_exti();

    __enable_irq();

    uart_print("\r\nReady. Send profile, e.g. 4152 or 415-\r\n");

    while (1) {
        __WFI();

        if (rx_event) {
            process_rx_queue();
        }
        if (pending_msgs) {
            print_pending_messages();
        }
    }
}
