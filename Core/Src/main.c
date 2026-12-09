#include "stm32f4xx.h"
#include <stdint.h>

// Перечисление режимов работы (огласно Варианту 3
typedef enum {
    MODE_AUTO = 0,      // 1. Автоматический (зависит от датчика света)
    MODE_CONSTANT,      // 2. Постоянное освещение
    MODE_ECO,           // 3. Экономичный (снижение яркости при отсутствии активности)
    MODE_SETUP,         // 4. Настройка параметров потенциометром
    MODE_OFF            // 5. Полное отключение работы
} SystemMode_t;

// Параметры для настройки
typedef enum {
    PARAM_THRESHOLD = 0, // Порог освещённости (день/ночь)
    PARAM_BRIGHTNESS,    // Базовая яркость фонаря
    PARAM_DELAY          // Время задержки до снижения яркости (в мс)
} SetupParam_t;

// Глобальные переменные состояния
volatile uint32_t system_ms = 0;            // Системное время в миллисекундах
SystemMode_t current_mode = MODE_AUTO;      // Текущий режим
SystemMode_t saved_mode = MODE_AUTO;        // Активный режим до выключения
SetupParam_t current_param = PARAM_THRESHOLD;

// Настраиваемые параметры (значения по умолчанию)
uint16_t light_threshold = 2000;            // Порог АЦП (0..4095)
uint16_t base_brightness = 800;             // Яркость ШИМ (0..1000)
uint32_t eco_delay_ms = 5000;               // Задержка 5 секунд (5000 мс)
uint32_t last_activity_time = 0;            // Время последнего обнаружения активности

// 1. Инициализация ШИМ на выводе PE9 (TIM1_CH1)
void TIM1_PWM_Init(void) {
    // Включаем питание
    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_TIM1EN);
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOEEN);

    // Передаем управление ножкой от процессора к таймеру
    CLEAR_BIT(GPIOE->MODER, GPIO_MODER_MODER9_Msk);
    SET_BIT(GPIOE->MODER, (2 << GPIO_MODER_MODER9_Pos));
    CLEAR_BIT(GPIOE->AFR[1], GPIO_AFRH_AFSEL9_Msk);
    SET_BIT(GPIOE->AFR[1], (1 << GPIO_AFRH_AFSEL9_Pos));

    // Задаем частоту мигания и начальную скорость
    TIM1->PSC = 16 - 1;     // 16 МГц / 16 = 1 МГц
    TIM1->ARR = 1000 - 1;   // Частота ШИМ = 1 кГц
    TIM1->CCR1 = 0;

    // Включаем режим ШИМ и защитный рубильник
    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_CC1S_Msk);
    SET_BIT(TIM1->CCMR1, TIM_CCMR1_OC1PE);
    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_OC1M);
    SET_BIT(TIM1->CCMR1, (6 << TIM_CCMR1_OC1M_Pos)); // PWM Mode 1
    SET_BIT(TIM1->CCER, TIM_CCER_CC1E);
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);

    // Запускаем таймер
    TIM1->EGR |= TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
}

// 2. Инициализация базового таймера TIM6 для отсчёта 1 мс
void TIM6_Timebase_Init(void) {
    SET_BIT(RCC->APB1ENR, RCC_APB1ENR_TIM6EN);

    TIM6->PSC = 16 - 1;     // 1 МГц (1 тик = 1 мкс)
    TIM6->ARR = 1000 - 1;   // Переполнение каждые 1000 мкс = 1 мс

    SET_BIT(TIM6->DIER, TIM_DIER_UIE);  // Разрешаем прерывание по переполнению
    NVIC_EnableIRQ(TIM6_DAC_IRQn);      // Включаем прерывание в контроллере NVIC
    SET_BIT(TIM6->CR1, TIM_CR1_CEN);    // Запускаем таймер
}

// Обработчик прерывания таймера TIM6 (вызывается каждую 1 мс)
void TIM6_DAC_IRQHandler(void) {
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR &= ~TIM_SR_UIF; // Сбрасываем флаг прерывания
        system_ms++;
    }
}

// 3. Инициализация АЦП1 для PA0 (датчик света) и PA1 (потенциометр)
void ADC1_Init(void) {
    // Подаём питание на нужные блоки
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOAEN);
    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_ADC1EN);

    // Переводим ножки в аналоговый режим
    SET_BIT(GPIOA->MODER, GPIO_MODER_MODER0 | GPIO_MODER_MODER1);
    CLEAR_BIT(GPIOA->PUPDR, GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD1);

    // Настраиваем скорость и режим работы АЦП
    CLEAR_BIT(ADC->CCR, ADC_CCR_ADCPRE);
    CLEAR_REG(ADC1->CR1);
    CLEAR_REG(ADC1->CR2);
    SET_BIT(ADC1->CR2, ADC_CR2_EOCS);

    // Даём время на зарядку конденсатора перед измерением
    MODIFY_REG(ADC1->SMPR2, ADC_SMPR2_SMP0, (4 << ADC_SMPR2_SMP0_Pos));
    MODIFY_REG(ADC1->SMPR2, ADC_SMPR2_SMP1, (4 << ADC_SMPR2_SMP1_Pos));
    CLEAR_REG(ADC1->SQR1);

    // Вкючаем АЦП
    SET_BIT(ADC1->CR2, ADC_CR2_ADON);
}

uint16_t ADC_Read_Polling(uint8_t channel) {
    // Проверка на затор
    if (READ_BIT(ADC1->SR, ADC_SR_OVR)) {
        CLEAR_BIT(ADC1->SR, ADC_SR_OVR);
    }

    // Выбор провода (мультиплексор)
    MODIFY_REG(ADC1->SQR3, ADC_SQR3_SQ1, (channel << ADC_SQR3_SQ1_Pos));

    // Команда измерить
    SET_BIT(ADC1->CR2, ADC_CR2_SWSTART);

    // Ожидание результата
    while (READ_BIT(ADC1->SR, ADC_SR_EOC) == 0);

    // Забираем число
    return READ_REG(ADC1->DR);
}

// 4. Инициализация кнопок (PC13, PF12, PF13) и встроенных светодиодов (PB0, PB7, PB14)
void GPIO_Controls_Init(void) {
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOCEN | RCC_AHB1ENR_GPIOFEN | RCC_AHB1ENR_GPIOBEN);

    // PC13 (встроенная кнопка USER, активный уровень 1) - вход без подтяжки
    CLEAR_BIT(GPIOC->MODER, GPIO_MODER_MODER13_Msk);
    CLEAR_BIT(GPIOC->PUPDR, GPIO_PUPDR_PUPD13_Msk);

    // PF12 и PF13 (внешние кнопки на GND, активный уровень 0) - вход с Pull-Up
    CLEAR_BIT(GPIOF->MODER, GPIO_MODER_MODER12_Msk | GPIO_MODER_MODER13_Msk);
    CLEAR_BIT(GPIOF->PUPDR, GPIO_PUPDR_PUPD12_Msk | GPIO_PUPDR_PUPD13_Msk);
    SET_BIT(GPIOF->PUPDR, (1 << GPIO_PUPDR_PUPD12_Pos) | (1 << GPIO_PUPDR_PUPD13_Pos));

    // PB0 (зелёный), PB7 (синий), PB14 (красный) - выходы для индикации режима
    CLEAR_BIT(GPIOB->MODER, GPIO_MODER_MODER0_Msk | GPIO_MODER_MODER7_Msk | GPIO_MODER_MODER14_Msk);
    SET_BIT(GPIOB->MODER, (1 << GPIO_MODER_MODER0_Pos) | (1 << GPIO_MODER_MODER7_Pos) | (1 << GPIO_MODER_MODER14_Pos));
}

// Вспомогательная функция индикации текущего режима на светодиодах платы Nucleo
void Update_Status_LEDs(void) {
    CLEAR_BIT(GPIOB->ODR, GPIO_ODR_OD0 | GPIO_ODR_OD7 | GPIO_ODR_OD14);
    switch (current_mode) {
        case MODE_AUTO:     SET_BIT(GPIOB->ODR, GPIO_ODR_OD0); break;  // Зелёный — Авто
        case MODE_CONSTANT: SET_BIT(GPIOB->ODR, GPIO_ODR_OD7); break;  // Синий — Постоянный
        case MODE_ECO:      SET_BIT(GPIOB->ODR, GPIO_ODR_OD0 | GPIO_ODR_OD7); break; // Зел+Син — Эконом
        case MODE_SETUP:    SET_BIT(GPIOB->ODR, GPIO_ODR_OD14); break; // Красный — Настройка
        case MODE_OFF:      break; // Все погашены — Выключено
    }
}

// Обработка нажатий кнопок с антидребезгом
void Process_Buttons(void) {
    static uint32_t last_btn_time = 0;
    static uint8_t prev_pf12 = 1;
    static uint8_t prev_pf13 = 1;

    // Кнопка активности (PC13): сбрасывает таймер ожидания при удержании или нажатии
    if (READ_BIT(GPIOC->IDR, GPIO_IDR_ID13)) {
        last_activity_time = system_ms;
    }

    // Опрос кнопок управления раз в 50 мс для защиты от дребезга
    if ((system_ms - last_btn_time) < 50) return;
    last_btn_time = system_ms;

    uint8_t curr_pf12 = (READ_BIT(GPIOF->IDR, GPIO_IDR_ID12) != 0);
    uint8_t curr_pf13 = (READ_BIT(GPIOF->IDR, GPIO_IDR_ID13) != 0);

    // Нажатие PF12: переключение режимов (если система не выключена)
    if (prev_pf12 == 1 && curr_pf12 == 0) {
        if (current_mode != MODE_OFF) {
            current_mode = (SystemMode_t)((current_mode + 1) % 4); // Цикл по 4 рабочим режимам
            if (current_mode == MODE_ECO) {
                last_activity_time = system_ms; // Сброс таймера при входе в Эконом
            }
        }
    }

    // Нажатие PF13: в режиме Настройки меняет параметр, в остальных — Вкл/Выкл системы
    if (prev_pf13 == 1 && curr_pf13 == 0) {
        if (current_mode == MODE_SETUP) {
            current_param = (SetupParam_t)((current_param + 1) % 3);
        } else if (current_mode == MODE_OFF) {
            current_mode = saved_mode; // Включаем обратно
        } else {
            saved_mode = current_mode;
            current_mode = MODE_OFF;   // Выключаем систему
        }
    }

    prev_pf12 = curr_pf12;
    prev_pf13 = curr_pf13;
}

int main(void) {
    // Вызываем функции настройки
    TIM1_PWM_Init();
    TIM6_Timebase_Init();
    ADC1_Init();
    GPIO_Controls_Init();

    while (1) {
        Process_Buttons();
        Update_Status_LEDs();

        // Считываем значения с датчика света (PA0) и потенциометра (PA1)
        uint16_t light_val = ADC_Read_Polling(0); // Чем ярче свет, тем больше значение (0..4095)
        uint16_t pot_val   = ADC_Read_Polling(1); // Положение потенциометра (0..4095)
        uint16_t target_pwm = 0;

        switch (current_mode) {
            case MODE_AUTO:
                // Если темнее порога — регулируем яркость обратно пропорционально свету
                if (light_val < light_threshold) {
                    target_pwm = ((uint32_t)(light_threshold - light_val) * 1000) / light_threshold;
                } else {
                    target_pwm = 0; // Днём фонарь выключен
                }
                break;

            case MODE_CONSTANT:
                // Постоянное освещение с заданной базовой яркостью
                target_pwm = base_brightness;
                break;

            case MODE_ECO:
                // Работает только в тёмное время суток
                if (light_val < light_threshold) {
                    if ((system_ms - last_activity_time) < eco_delay_ms) {
                        target_pwm = base_brightness;       // Есть активность -> полная яркость
                    } else {
                        target_pwm = base_brightness / 4;   // Нет активности -> ступенчатое снижение до 25%
                    }
                } else {
                    target_pwm = 0;
                }
                break;

            case MODE_SETUP:
                // Настройка выбранного параметра потенциометром
                if (current_param == PARAM_THRESHOLD) {
                    light_threshold = pot_val;              // Порог: 0..4095
                    target_pwm = 500;                       // Контрольная подсветка 50%
                } else if (current_param == PARAM_BRIGHTNESS) {
                    base_brightness = (pot_val * 1000) / 4095; // Яркость: 0..1000
                    target_pwm = base_brightness;           // Сразу видим настраиваемую яркость
                } else if (current_param == PARAM_DELAY) {
                    // Задержка от 1 до 15 секунд (1000..15000 мс)
                    eco_delay_ms = 1000 + ((uint32_t)pot_val * 14000) / 4095;
                    target_pwm = 200;
                }
                break;

            case MODE_OFF:
                target_pwm = 0; // Полное отключение
                break;
        }

        // Ограничиваем значение сверху (не больше ARR = 999) и обновляем ШИМ
        if (target_pwm > 999) target_pwm = 999;
        TIM1->CCR1 = target_pwm;
    }
}
