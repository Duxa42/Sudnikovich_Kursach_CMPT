#include "stm32f4xx.h"

// Настройка тактирования и ШИМ на выводе PE9 (TIM1_CH1)
void TIM1_PWM_Init(void) {
    // 1. Включаем тактирование TIM1 и порта GPIOE
    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_TIM1EN);
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOEEN);

    // 2. Настраиваем пин PE9 в режим альтернативной функции AF1 (TIM1_CH1)
    CLEAR_BIT(GPIOE->MODER, GPIO_MODER_MODER9_Msk);
    SET_BIT(GPIOE->MODER, (2 << GPIO_MODER_MODER9_Pos));
    CLEAR_BIT(GPIOE->AFR[1], GPIO_AFRH_AFSEL9_Msk);
    SET_BIT(GPIOE->AFR[1], (1 << GPIO_AFRH_AFSEL9_Pos)); // AF1

    // 3. Настраиваем частоту ШИМ (по умолчанию SYSCLK = 16 МГц после сброса)
    // Делитель 16 -> частота счета 1 МГц
    TIM1->PSC = 16 - 1;
    // Период ШИМ = 1000 тиков -> частота ШИМ = 1 кГц
    TIM1->ARR = 1000 - 1;
    // Начальная яркость = 0 (светодиод выключен)
    TIM1->CCR1 = 0;

    // 4. Настраиваем канал 1 в режим PWM Mode 1 с предзагрузкой
    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_CC1S_Msk);
    SET_BIT(TIM1->CCMR1, TIM_CCMR1_OC1PE);
    CLEAR_BIT(TIM1->CCMR1, TIM_CCMR1_OC1M);
    SET_BIT(TIM1->CCMR1, (6 << TIM_CCMR1_OC1M_Pos)); // 110 = PWM Mode 1

    // 5. Разрешаем выход канала 1 и главный выход (MOE) для Advanced-таймера
    SET_BIT(TIM1->CCER, TIM_CCER_CC1E);
    SET_BIT(TIM1->BDTR, TIM_BDTR_MOE);

    // 6. Применяем настройки и запускаем таймер
    TIM1->EGR |= TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
}

// Настройка АЦП1 для опроса PA0 (канал 0) и PA1 (канал 1)
void ADC1_Init(void) {
    // 1. Включаем тактирование GPIOA и ADC1
    SET_BIT(RCC->AHB1ENR, RCC_AHB1ENR_GPIOAEN);
    SET_BIT(RCC->APB2ENR, RCC_APB2ENR_ADC1EN);

    // 2. Настраиваем PA0 и PA1 в аналоговый режим (MODER = 11) без подтяжек
    SET_BIT(GPIOA->MODER, GPIO_MODER_MODER0 | GPIO_MODER_MODER1);
    CLEAR_BIT(GPIOA->PUPDR, GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD1);

    // 3. Делитель частоты АЦП /2 (при APB2 = 16 МГц получим 8 МГц, что < 36 МГц)
    CLEAR_BIT(ADC->CCR, ADC_CCR_ADCPRE);

    // 4. Разрешение 12 бит (0..4095), одиночный режим, выравнивание по правому краю
    CLEAR_REG(ADC1->CR1);
    CLEAR_REG(ADC1->CR2);
    SET_BIT(ADC1->CR2, ADC_CR2_EOCS);

    // 5. Время выборки 84 цикла для каналов 0 и 1 для точного чтения потенциометра
    MODIFY_REG(ADC1->SMPR2, ADC_SMPR2_SMP0, (4 << ADC_SMPR2_SMP0_Pos));
    MODIFY_REG(ADC1->SMPR2, ADC_SMPR2_SMP1, (4 << ADC_SMPR2_SMP1_Pos));

    // 6. Длина последовательности = 1 преобразование (L = 0000)
    CLEAR_REG(ADC1->SQR1);

    // 7. Включаем питание АЦП
    SET_BIT(ADC1->CR2, ADC_CR2_ADON);
}

// Функция чтения значения с выбранного канала АЦП (из Таблицы 2 методички)
uint16_t ADC_Read_Polling(uint8_t channel) {
    if (READ_BIT(ADC1->SR, ADC_SR_OVR)) {
        CLEAR_BIT(ADC1->SR, ADC_SR_OVR);
    }
    MODIFY_REG(ADC1->SQR3, ADC_SQR3_SQ1, (channel << ADC_SQR3_SQ1_Pos));
    SET_BIT(ADC1->CR2, ADC_CR2_SWSTART);
    while (READ_BIT(ADC1->SR, ADC_SR_EOC) == 0);
    return READ_REG(ADC1->DR);
}

int main(void) {
    TIM1_PWM_Init();
    ADC1_Init();

    while (1) {
        // Здесь будет основной алгоритм
    }
}
