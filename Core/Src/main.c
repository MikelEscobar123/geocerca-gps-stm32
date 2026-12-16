/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Geocerca GPS (version final simplificada) - NUCLEO-F091RC, 8 MHz
  ******************************************************************************
  * Que hace el programa:
  *   - Recibe las tramas NMEA del GPS Parallax 28146 por USART1 (4800, solo RX).
  *   - Al pulsar PB3 guarda la posicion actual como origen.
  *   - Calcula la distancia al origen y enciende la alarma si pasa de 30 m.
  *   - Envia el estado al PC por USART2 (ST-LINK, 115200) para tools/monitor.html.
  *
  * Conexiones:
  *   GPS        USART1 RX  PB7 (4800 8N1, NMEA)
  *   PC         USART2 TX  PA2 por el ST-LINK (115200)
  *   Rojo       PA8  alarma (d > 30 m)
  *   Amarillo   PA9  TIM1_CH2 PWM 1 kHz (PSC = 7, ARR = 999), brillo = distancia / 30 m
  *   Verde      PA10 (rapido = sin GPS, lento = listo, fijo = origen guardado)
  *   Pulsador   PB3 (a 3V3, pull-down interno): guardar origen
  *
  * Parametros en main.h. Interrupciones del SysTick y del pulsador en stm32f0xx_it.c
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>  //sprintf
#include <string.h> //strlen, strchr, strcmp, strcat
#include <stdlib.h> //atoi, atof, strtol
#include <math.h>   //sin, cos, atan2, sqrt, M_PI
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define GPS_TIMEOUT_MS   3000U  // Sin posicion valida este tiempo = sin GPS, U de Unsigned
#define GPS_MIN_SATS     4U     // Satelites minimos para aceptar la posicion
#define GPS_MAX_HDOP     5.0    // HDOP maximo para aceptar la posicion, medir distribución geométrica de los satélites
#define TELEMETRIA_MS    250U   // Linea "GPS=..." 4 veces por segundo
#define SATELITES_MS     1000U  // Linea "SAT ..." una vez por segundo
#define RX_VIVO_MS       2000U  // Sin tramas del GPS este tiempo = modulo sin datos
#define TAM_TRAMA        100    // Tamano de rxBuffer y trama (una trama NMEA mide como mucho 82 caracteres)
#define MAX_CAMPOS       24     // Campos maximos de una trama
#define MAX_SATS         16     // Satelites guardados de las tramas GSV
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint32_t ms = 0; //Milisegundos desde el arranque (SysTick)

//Pulsador PB3
volatile uint8_t flagDownPB3 = 0;
volatile uint32_t PB3_ultimo = 0;

//Posicion y geocerca
double latitud = 0, longitud = 0, hdop = 0;
double latOrigen = 0, lonOrigen = 0, distancia = 0; 
uint8_t satelites = 0;
uint8_t gpsValido = 0, origenGuardado = 0, fuera = 0;
uint32_t ultimoFix = 0; //Instante (ms) de la ultima posicion valida

//Satelites a la vista (tramas GSV, solo para el monitor)
uint8_t satVista = 0, satNum = 0, satListos = 0;
uint8_t satPrn[MAX_SATS] = {0}, satElev[MAX_SATS] = {0}, satSnr[MAX_SATS] = {0};
uint16_t satAzim[MAX_SATS] = {0};

//UART1: recepción del GPS
uint8_t rxByte = 0, rxPtr = 0; 
uint8_t rxBuffer[TAM_TRAMA] = {0}; //Trama que se esta recibiendo
char trama[TAM_TRAMA] = {0};       //Ultima trama completa (sin el '$')
volatile uint8_t rxFlag = 0;       //1: ha llegado una trama nueva
uint32_t ultimaTrama = 0;          //Instante (ms) de la ultima trama correcta

//UART2: telemetria al PC
char txBuf[280];
uint32_t ultimoEstado = 0, ultimoSat = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//ddmm.mmmm -> grados decimales. Ejemplo: 4316.25701 N -> 43 + 16.25701 / 60
double aGrados(char *texto, char hemisferio){
  double valor = atof(texto);
  int grados = (int)(valor / 100);
  double resultado = grados + (valor - grados * 100) / 60.0;

  if(hemisferio == 'S' || hemisferio == 'W'){
    resultado = -resultado;
  }
  return resultado;
}

//Distancia en metros entre dos puntos (Haversine, radio de la Tierra = 6371000 m)
double calcularDistancia(double lat1, double lon1, double lat2, double lon2){
  double rad = M_PI / 180.0; //Grados -> radianes
  double sLat = sin((lat2 - lat1) * rad / 2);
  double sLon = sin((lon2 - lon1) * rad / 2);
  double a = sLat * sLat + cos(lat1 * rad) * cos(lat2 * rad) * sLon * sLon;

  return 2 * 6371000.0 * atan2(sqrt(a), sqrt(1 - a));
}

//GGA: [2] lat [3] N/S [4] lon [5] E/W [6] calidad [7] satelites [8] HDOP
void leerGGA(char *campo[], uint8_t n){ //GGA: posición, y como de fiable es
  if(n < 9){
    return;
  }
  uint8_t calidad = atoi(campo[6]); //atoi -> ASCII to Integer, convertir texto a número entero
  uint8_t sats = atoi(campo[7]);
  double dilucion = atof(campo[8]);

  //Calidad 1 (GPS) o 2 (DGPS), satelites y precision suficientes, y coordenadas presentes
  if((calidad != 1 && calidad != 2) || sats < GPS_MIN_SATS || dilucion > GPS_MAX_HDOP
     || campo[2][0] == '\0' || campo[4][0] == '\0'){
    gpsValido = 0; //El GPS dice que no tiene posicion
    return;
  }
  latitud = aGrados(campo[2], campo[3][0]);
  longitud = aGrados(campo[4], campo[5][0]);
  satelites = sats;
  hdop = dilucion;
  gpsValido = 1;
  ultimoFix = ms;

  if(origenGuardado == 1){
    distancia = calcularDistancia(latOrigen, lonOrigen, latitud, longitud);
    //Sin GPS no se entra aqui, asi que el rojo conserva su estado
    if(distancia > 30){ //Radio de la zona segura: 30 m
      fuera = 1;
    }else{
      fuera = 0;
    }
  }
}

//GSV: [1] total de tramas [2] numero de trama [3] satelites a la vista
//     y por cada satelite: prn, elevacion, azimut, senal
//La lista llega repartida en varias tramas; con la ultima esta completa
void leerGSV(char *campo[], uint8_t n){ //GSV: lista de satélites a la vista
  if(n < 4){
    return;
  }
  if(atoi(campo[2]) == 1){ //Primera trama: lista nueva
    satNum = 0;
    satVista = atoi(campo[3]);
  }
  for(uint8_t i = 4; i + 3 < n && satNum < MAX_SATS; i += 4){
    satPrn[satNum] = atoi(campo[i]);
    satElev[satNum] = atoi(campo[i + 1]);
    satAzim[satNum] = atoi(campo[i + 2]);
    satSnr[satNum] = atoi(campo[i + 3]);
    satNum++;
  }
  if(atoi(campo[2]) == atoi(campo[1])){ //Ultima trama
    satListos = satNum;
  }
}

//Checksum: XOR de los caracteres hasta el '*', comparado con el hexadecimal de detras
//Ejemplo: GPGGA,120000.00,4316.25701,N,00256.38150,W,1,08,0.9,...*4B
uint8_t checksumOK(char *texto){ //Checksum: verificar si la trama ha llegado bien o se ha corrompido `por el camino
  char *asterisco = strchr(texto, '*');
  uint8_t suma = 0;

  if(asterisco == NULL || strlen(asterisco) != 3){
    return 0;
  }
  for(uint8_t i = 0; texto[i] != '*'; i++){
    suma ^= texto[i];
  }
  if(suma == strtol(asterisco + 1, NULL, 16)){
    return 1;
  }
  return 0;
}

//Cambia cada ',' por '\0' y guarda donde empieza cada campo. Devuelve cuantos hay
uint8_t separarCampos(char *texto, char *campo[]){ 
  uint8_t n = 0;
  char *asterisco = strchr(texto, '*');

  *asterisco = '\0'; //Quitamos el checksum
  campo[n] = texto;
  n++;
  for(uint8_t i = 0; texto[i] != '\0' && n < MAX_CAMPOS; i++){
    if(texto[i] == ','){
      texto[i] = '\0';
      campo[n] = &texto[i + 1];
      n++;
    }
  }
  return n;
}

//Trama completa recibida: se comprueba y, si es GGA o GSV, se lee
void procesarTrama(void){
  char *campo[MAX_CAMPOS];
  uint8_t n = 0;

  if(checksumOK(trama) == 0){
    return; //Trama corrupta
  }
  ultimaTrama = ms;
  n = separarCampos(trama, campo);
  if(strlen(campo[0]) != 5){
    return;
  }
  //"GPGGA" -> a partir de la posicion 2 queda "GGA"
  if(strcmp(&campo[0][2], "GGA") == 0){
    leerGGA(campo, n);
  }else if(strcmp(&campo[0][2], "GSV") == 0){
    leerGSV(campo, n);
  }
}

//Telemetria para tools/monitor.html: lista de satelites cada segundo y estado 4 veces por segundo
void enviarTelemetria(void){
  uint8_t rx = 0, vista = 0, lista = 0, conSenal = 0;
  char sat[24];

  //Llegan tramas del GPS? Si no, no hay satelites que mandar
  if(ultimaTrama != 0 && ms - ultimaTrama < RX_VIVO_MS){
    rx = 1;
    vista = satVista;
    lista = satListos;
  }

  //Linea "SAT VIS=.. L=prn:elev:azim:snr,..."
  if(ms - ultimoSat >= SATELITES_MS){
    ultimoSat = ms;
    sprintf(txBuf, "SAT VIS=%u L=", vista);
    for(uint8_t i = 0; i < lista; i++){
      if(i > 0){
        strcat(txBuf, ",");
      }
      sprintf(sat, "%u:%u:%u:%u", satPrn[i], satElev[i], satAzim[i], satSnr[i]);
      strcat(txBuf, sat);
    }
    strcat(txBuf, "\r\n");
    HAL_UART_Transmit(&huart2, (uint8_t*) txBuf, strlen(txBuf), 1000);
  }

  //Linea "GPS=..." con el estado
  if(ms - ultimoEstado >= TELEMETRIA_MS){
    ultimoEstado = ms;
    for(uint8_t i = 0; i < lista; i++){
      if(satSnr[i] > 0){
        conSenal++;
      }
    }
    sprintf(txBuf,
            "GPS=%u SAT=%u HDOP=%.1f LAT=%.6f LON=%.6f ORIGEN=%u LAT0=%.6f LON0=%.6f "
            "D=%.1fm R=%u FUERA=%u PWM=%lu T=%lu VIS=%u SEN=%u RX=%u\r\n",
            gpsValido, satelites, hdop, latitud, longitud, origenGuardado, latOrigen, lonOrigen,
            distancia, 30, fuera, TIM1->CCR2, ms, vista, conSenal, rx);
    HAL_UART_Transmit(&huart2, (uint8_t*) txBuf, strlen(txBuf), 1000);
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint8_t verde = 0; //Estado del LED verde en esta vuelta del bucle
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
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  //PWM del LED amarillo (TIM1_CH2, PA9)
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  //UART1: recibir del GPS byte a byte
  HAL_UART_Receive_IT(&huart1, &rxByte, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    //Trama nueva del GPS
    if(rxFlag == 1){
      procesarTrama();
      rxFlag = 0; 
    }

    //Sin posicion valida en GPS_TIMEOUT_MS = sin GPS
    if(ms - ultimoFix >= GPS_TIMEOUT_MS){
      gpsValido = 0;
    }

    //Al pulsar, guardamos la posición como origen
    if(flagDownPB3 == 1){
      flagDownPB3 = 0;
      if(gpsValido == 1){
        latOrigen = latitud;
        lonOrigen = longitud;
        origenGuardado = 1;
        distancia = 0;
        fuera = 0;
      }
    }

    //Led Amarillo -> PWM
    //Al alcanzar los 30m, se alcanza el 100% de brillo
    if(gpsValido == 0 || origenGuardado == 0){
      TIM1->CCR2 = 0;
    }else if(distancia >= 30){
      TIM1->CCR2 = TIM1->ARR + 1; //100 %
    }else{
      TIM1->CCR2 = (TIM1->ARR + 1) * distancia / 30;
    }

    //Nos avisa si salimos de la geocerca
    if(fuera == 1){
      GPIOA->BSRR = (1UL << 8);  //Encendido
    }else{
      GPIOA->BSRR = (1UL << 24); //Apagado
    }

    //Led verde
    if(gpsValido == 0){
      verde = (ms / 100) % 2; //Sin GPS: parpadeo rapido (100 ms encendido, 100 ms apagado)
    }else if(origenGuardado == 0){
      verde = (ms / 500) % 2; //Listo para guardar: parpadeo lento (500 ms / 500 ms)
    }else{
      verde = 1;              //Origen guardado: fijo
    }
    if(verde == 1){
      GPIOA->BSRR = (1UL << 10); 
    }else{
      GPIOA->BSRR = (1UL << 26); 
    }

    enviarTelemetria(); //Enviamos la lista de satélites, y miramos nuestro estado en la geocerca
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_USART2;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  *        PWM del LED amarillo (PA9, TIM1_CH2)
  *        8 MHz / (PSC + 1) / (ARR + 1) = 8 MHz / 8 / 1000 = 1 kHz
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 7;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART1 Initialization Function (GPS, 4800 8N1)
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 4800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function (ST-LINK VCP, 115200 8N1, solo se usa TX)
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8|GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA8 (rojo) PA10 (verde) */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PB3 (pulsador -> 3V3, pull-down interno) */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI2_3_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
//Ha llegado un byte del GPS (como en clase):
//  '$' empieza la trama, '\n' la termina (se copia a trama[] y se activa rxFlag), '\r' se ignora
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *UartHandle){
  if(rxByte == '$'){
    rxPtr = 0;
  }
  else if(rxByte == '\n'){
    //Solo si el bucle ya ha leido la trama anterior
    if(rxFlag == 0){
      for(uint8_t i = 0; i < rxPtr; i++){
        trama[i] = rxBuffer[i];
      }
      trama[rxPtr] = '\0';
      rxFlag = 1;
    }
    rxPtr = 0;
  }
  else if(rxByte != '\r'){
    rxBuffer[rxPtr++] = rxByte;
  }
  //Nunca dejar que sobrepase el espacio reservado (hace falta sitio para el '\0')
  if(rxPtr > TAM_TRAMA - 2){
    rxPtr = TAM_TRAMA - 2;
  }
  HAL_UART_Receive_IT(&huart1, &rxByte, 1); //Siguiente byte
}

//Error en la UART (ruido, desbordamiento): la HAL deja de recibir, asi que la reactivamos
void HAL_UART_ErrorCallback(UART_HandleTypeDef *UartHandle){
  rxPtr = 0;
  HAL_UART_Receive_IT(&huart1, &rxByte, 1);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* Error de configuracion: rojo y verde fijos. */
  __disable_irq();
  GPIOA->BSRR = (1UL << 8) | (1UL << 10); //Rojo (PA8) y verde (PA10) encendidos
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
