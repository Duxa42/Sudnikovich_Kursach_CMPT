#include "stm32f4xx.h"
#include <stdint.h>

// Режимы работы согласно Варианту 23
typedef enum {
    MODE_NORMAL = 0,    // 1. Обычный: перемещение по запросу
    MODE_AUTO_CYCLE,    // 2. Автоматический цикл: последовательное движение между этажами
    MODE_EDU,           // 3. Учебный: пошаговое перемещение с подтверждением
    MODE_SETUP,         // 4. Настройка: скорость и время остановки
    MODE_OFF            // 5. Выключение: возврат в безопасное состояние (1 этаж)
} SystemMode_t;

// Параметры для настройки
typedef enum {
    PARAM_SPEED = 0,    // Скорость перемещения (задержка на 1 шаг ШИМ, мс)
    PARAM_STOP_TIME     // Время стоянки на этаже в авто-цикле (мс)
} SetupParam_t;

// Глобальные переменные времени и состояния
volatile uint32_t system_ms = 0;
SystemMode_t current_mode = MODE_NORMAL;
SystemMode_t saved_mode = MODE_NORMAL;
SetupParam_t current_param = PARAM_SPEED;

// Позиции сервопривода для 3 этажей (в микросекундах импульса: 1000..2000 мкс)
const uint16_t floor_pwm[3] = {1000, 1500, 2000};
uint8_t current_floor = 0;      // Текущий этаж (0 -> 1-й, 1 -> 2-й, 2 -> 3-й)
uint8_t target_floor = 0;       // Целевой этаж
uint16_t current_pwm = 1000;    // Текущая позиция сервопривода

// Настраиваемые параметры
uint16_t step_delay_ms = 10;    // Чем меньше число, тем быстрее едет лифт (2..30 мс)
uint32_t floor_wait_ms = 2000;  // Время остановки на этаже (1000..10000 мс)

// Вспомогательные переменные логики
uint32_t last_move_time = 0;
uint32_t wait_start_time = 0;
uint8_t is_waiting_on_floor = 0;
int8_t auto_direction = 1;      // Направление в авто-цикле (+1 вверх, -1 вниз)
uint8_t edu_step_approved = 0;  // Флаг подтверждения шага в учебном режиме

// 1. Инициализация ШИМ 50 Гц на PE9 (TIM1_CH1) для сервопривода
void TIM1_Servo_Init(void) {
    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_TIM1EN);
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOEEN);

    CLEAR_BIT(GPIOE->MODER, GPIO_MODER_MODER9_Msk);
    SET_BIT(GPIOE->MODER, (2 << GPIO_MODER_MODER9_Pos));
    CLEAR_BIT(GPIOE->AFR[1], GPIO_AFRH_AFSEL9_Msk);
    SET_BIT(GPIOE->AFR[1], (1 << GPIO_AFRH_AFSEL9_Pos));

    // При тактировании 16 МГц: 16 МГц / 16 = 1 МГц (1 тик = 1 мкс)
    TIM1->PSC = 16 - 1;
    TIM1->ARR = 20000 - 1;  // Период 20 000 мкс = 20 мс (частота 50 Гц)
    TIM1->CCR1 = 1000;      // Начальное положение — 1-й этаж (1 мс)

    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_CC1S_Msk);
    SET_BIT(TIM1->CCMR1, TIM_CCMR1_OC1PE);
    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_OC1M);
    SET_BIT(TIM1->CCMR1, (6 << TIM_CCMR1_OC1M_Pos)); // PWM Mode 1
    SET_BIT(TIM1->CCER, TIM_CCER_CC1E);
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);

    TIM1->EGR |= TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
}

// 2. Инициализация базового таймера TIM6 для отсчёта 1 мс
void TIM6_Timebase_Init(void) {
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM6EN);
    TIM6->PSC = 16 - 1;     // 1 МГц
    TIM6->ARR = 1000 - 1;   // Прерывание каждые 1000 мкс = 1 мс

    SET_BIT(TIM6->DIER, TIM_DIER_UIE);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    SET_BIT(TIM6->CR1, TIM_CR1_CEN);
}

void TIM6_DAC_IRQHandler(void) {
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR &= ~TIM_SR_UIF;
        system_ms++;
    }
}

// 3. Инициализация АЦП1 для PA0 (потенциометр)
void ADC1_Init(void) {
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOAEN);
    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_ADC1EN);

    SET_BIT(GPIOA->MODER, GPIO_MODER_MODER0);
    CLEAR_BIT(GPIOA->PUPDR, GPIO_PUPDR_PUPD0);

    CLEAR_BIT(ADC->CCR, ADC_CCR_ADCPRE);
    CLEAR_REG(ADC1->CR1);
    CLEAR_REG(ADC1->CR2);
    SET_BIT(ADC1->CR2, ADC_CR2_EOCS);

    MODIFY_REG(ADC1->SMPR2, ADC_SMPR2_SMP0, (4 << ADC_SMPR2_SMP0_Pos));
    CLEAR_REG(ADC1->SQR1);
    CLEAR_REG(ADC1->SQR3);

    SET_BIT(ADC1->CR2, ADC_CR2_ADON);
}

uint16_t ADC_Read_Polling(void) {
    if (READ_BIT(ADC1->SR, ADC_SR_OVR)) {
        CLEAR_BIT(ADC1->SR, ADC_SR_OVR);
    }
    SET_BIT(ADC1->CR2, ADC_CR2_SWSTART);
    while (READ_BIT(ADC1->SR, ADC_SR_EOC) == 0);
    return READ_REG(ADC1->DR);
}

// 4. Инициализация кнопок (PC13, PF12, PF13) и светодиодов этажей (PB0, PB7, PB14)
void GPIO_Controls_Init(void) {
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOBEN);

    // PC13 (встроенная синяя кнопка USER, активная 1)
    CLEAR_BIT(GPIOC->MODER, GPIO_MODER_MODER13_Msk);
    CLEAR_BIT(GPIOC->PUPDR, GPIO_PUPDR_PUPD13_Msk);

    // PF12 и PF13 (внешние кнопки на GND, Pull-Up)
    CLEAR_BIT(GPIOF->MODER, GPIO_MODER_MODER12_Msk | GPIO_MODER_MODER13_Msk);
    CLEAR_BIT(GPIOF->PUPDR, GPIO_PUPDR_PUPD12_Msk | GPIO_PUPDR_PUPD13_Msk);
    SET_BIT(GPIOF->PUPDR, (1 << GPIO_PUPDR_PUPD12_Pos) | (1 << GPIO_PUPDR_PUPD13_Pos));

    // PB0 (1 этаж), PB7 (2 этаж), PB14 (3 этаж)
    CLEAR_BIT(GPIOB->MODER, GPIO_MODER_MODER0_Msk | GPIO_MODER_MODER7_Msk | GPIO_MODER_MODER14_Msk);
    SET_BIT(GPIOB->MODER, (1 << GPIO_MODER_MODER0_Pos) | (1 << GPIO_MODER_MODER7_Pos) | (1 << GPIO_MODER_MODER14_Pos));
}

// Индикация текущего этажа на светодиодах (в режиме настройки мигают все)
void Update_Floor_LEDs(void) {
    CLEAR_BIT(GPIOB->ODR, GPIO_ODR_OD0 | GPIO_ODR_OD7 | GPIO_ODR_OD14);

    if (current_mode == MODE_SETUP) {
        if ((system_ms / 250) % 2 == 0) {
            SET_BIT(GPIOB->ODR, GPIO_ODR_OD0 | GPIO_ODR_OD7 | GPIO_ODR_OD14);
        }
        return;
    }

    // Расчётное определение текущего этажа по положению сервопривода
    if (current_pwm < 1250) {
        current_floor = 0;
        SET_BIT(GPIOB->ODR, GPIO_ODR_OD0);  // 1-й этаж (Зелёный)
    } else if (current_pwm < 1750) {
        current_floor = 1;
        SET_BIT(GPIOB->ODR, GPIO_ODR_OD7);  // 2-й этаж (Синий)
    } else {
        current_floor = 2;
        SET_BIT(GPIOB->ODR, GPIO_ODR_OD14); // 3-й этаж (Красный)
    }
}

// Обработка нажатий кнопок с антидребезгом
void Process_Buttons(void) {
    static uint32_t last_btn_time = 0;
    static uint8_t prev_pc13 = 0;
    static uint8_t prev_pf12 = 1;
    static uint8_t prev_pf13 = 1;

    if ((system_ms - last_btn_time) < 50) return;
    last_btn_time = system_ms;

    uint8_t curr_pc13 = (READ_BIT(GPIOC->IDR, GPIO_IDR_ID13) != 0);
    uint8_t curr_pf12 = (READ_BIT(GPIOF->IDR, GPIO_IDR_ID12) != 0);
    uint8_t curr_pf13 = (READ_BIT(GPIOF->IDR, GPIO_IDR_ID13) != 0);

    // Нажатие PC13: вызов этажа (в Обычном) или подтверждение этапа (в Учебном)
    if (prev_pc13 == 0 && curr_pc13 == 1) {
        if (current_mode == MODE_NORMAL) {
            target_floor = (target_floor + 1) % 3; // Переключаем целевой этаж: 1 -> 2 -> 3
        } else if (current_mode == MODE_EDU) {
            edu_step_approved = 1; // Разрешаем выполнение следующего этапа
        }
    }

    // Нажатие PF12: переключение режимов (1..4)
    if (prev_pf12 == 1 && curr_pf12 == 0) {
        if (current_mode != MODE_OFF) {
            current_mode = (SystemMode_t)((current_mode + 1) % 4);
            is_waiting_on_floor = 0;
            edu_step_approved = 0;
        }
    }

    // Нажатие PF13: в Настройке меняет параметр, в остальных — Вкл/Выкл
    if (prev_pf13 == 1 && curr_pf13 == 0) {
        if (current_mode == MODE_SETUP) {
            current_param = (SetupParam_t)((current_param + 1) % 2);
        } else if (current_mode == MODE_OFF) {
            current_mode = saved_mode;
        } else {
            saved_mode = current_mode;
            current_mode = MODE_OFF;
        }
    }

    prev_pc13 = curr_pc13;
    prev_pf12 = curr_pf12;
    prev_pf13 = curr_pf13;
}

// Функция плавного перемещения кабины к целевому этажу
void Move_Elevator_Step(uint16_t target_pos) {
    if ((system_ms - last_move_time) >= step_delay_ms) {
        last_move_time = system_ms;
        if (current_pwm < target_pos) {
            current_pwm += 5;
            if (current_pwm > target_pos) current_pwm = target_pos;
        } else if (current_pwm > target_pos) {
            current_pwm -= 5;
            if (current_pwm < target_pos) current_pwm = target_pos;
        }
        TIM1->CCR1 = current_pwm;
    }
}

int main(void) {
    TIM1_Servo_Init();
    TIM6_Timebase_Init();
    ADC1_Init();
    GPIO_Controls_Init();

    while (1) {
        Process_Buttons();
        Update_Floor_LEDs();
        uint16_t pot_val = ADC_Read_Polling();

        switch (current_mode) {
            case MODE_NORMAL:
                // Едем к этажу, выбранному кнопкой PC13
                Move_Elevator_Step(floor_pwm[target_floor]);
                break;

            case MODE_AUTO_CYCLE:
                // Последовательное перемещение между этажами с остановкой
                if (current_pwm != floor_pwm[target_floor]) {
                    Move_Elevator_Step(floor_pwm[target_floor]);
                    is_waiting_on_floor = 0;
                } else {
                    if (!is_waiting_on_floor) {
                        is_waiting_on_floor = 1;
                        wait_start_time = system_ms;
                    } else if ((system_ms - wait_start_time) >= floor_wait_ms) {
                        // Выбираем следующий этаж (1 -> 2 -> 3 -> 2 -> 1)
                        if (target_floor == 2) auto_direction = -1;
                        if (target_floor == 0) auto_direction = 1;
                        target_floor += auto_direction;
                        is_waiting_on_floor = 0;
                    }
                }
                break;

            case MODE_EDU:
                // Учебный: каждый переход на следующий этаж требует нажатия PC13
                if (current_pwm != floor_pwm[target_floor]) {
                    Move_Elevator_Step(floor_pwm[target_floor]);
                } else if (edu_step_approved) {
                    edu_step_approved = 0;
                    target_floor = (target_floor + 1) % 3;
                }
                break;

            case MODE_SETUP:
                // Настройка скорости или времени стоянки потенциометром
                if (current_param == PARAM_SPEED) {
                    // Задержка шага от 2 мс (быстро) до 30 мс (медленно)
                    step_delay_ms = 2 + ((uint32_t)pot_val * 28) / 4095;
                } else {
                    // Время стоянки на этаже от 1 до 10 секунд
                    floor_wait_ms = 1000 + ((uint32_t)pot_val * 9000) / 4095;
                }
                break;

            case MODE_OFF:
                // Выключение: возврат в безопасное состояние (1-й этаж)
                target_floor = 0;
                Move_Elevator_Step(floor_pwm[0]);
                break;
        }
    }
}

