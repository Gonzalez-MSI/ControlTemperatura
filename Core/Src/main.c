/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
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
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "stdlib.h"
#include <stdbool.h>
#include "string.h"
#include "arm_math.h"
#include "ds18b20.h"
#include "st7735.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum{

	SENSOR_CONVIRTIENDO = 0,
	SENSOR_LEYENDO = 1,
	SENSOR_REPOSO = 2

}sensor_state_t;

static sensor_state_t sensor_state = SENSOR_REPOSO;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* --- Tiempos --- */
#define PERIODO_MUESTREO_MS 1000
#define FILTRO_ANTIRREBOTE_MS 300

/* --- Sensor  --- */
#define TEMP_ENCENDIDO_SENSOR 85.0f
#define TEMP_INVALIDA_CERO 0.0f

/* --- Filtros  --- */
#define ALPHA_FILTRO_PI 0.33f
#define ALPHA_TEMPERATURA_RAPIDA 0.65f
#define ALPHA_PENDIENTE 0.40f

/* --- Controlador --- */
#define KP_INIT 8.0f
#define KI_INIT 0.06f
#define KD_INIT 125.0f
/*-----------------------------------*/
#define BANDA_INTEGRACION 12.0f
#define MAX_PWM_INTEGRAL 40.0f
#define PWM_MAX 100.0f
#define PWM_MIN 0.0f
#define PWM_CUENTAS_POR_PORCENTAJE 100u
/*-----------------------------------*/

/* --- Display ST7735: posiciones en pixeles --- */
/* Filas (Y) */
#define pos_titulo_y          5  /* titulo "Monitor de control"   */
#define pos_separador_y      16  /* linea amarilla bajo el titulo */
#define pos_etiqueta_temp_y  26  /* etiqueta "Temperatura:"       */
#define pos_valor_temp_y     49  /* valor de temperatura          */
#define pos_etiqueta_obj_y   73  /* etiqueta "Objetivo:"          */
#define pos_valor_obj_y      93  /* valor de temperatura objetivo */
#define pos_estado_y        115  /* linea de estado On/Off        */

/* Columnas (X) */
#define pos_izquierda_x       0  /* etiquetas y estado            */
#define pos_titulo_x         15  /* titulo                        */
#define pos_valor_x          33  /* valores numericos             */
#define pos_marca_unidad_x  110  /* marca de la unidad            */
#define pos_letra_unidad_x  112  /* letra "C"                     */

/* Tamanos */
#define grosor_separador      1  /* grosor de la linea separadora */
#define ancho_marca_unidad    3  /* ancho de la marca de unidad   */
#define alto_marca_unidad     2  /* alto de la marca de unidad    */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
ds18b20_t ds18_sensor;

char screen_buffer[64];
char txt_tempC[32];
char txt_targetT[32];
char txt_ctrl_state[32];

char pc_buffer[64];
char hc05_tx_buffer[64];

extern DMA_HandleTypeDef hdma_usart3_rx;
uint8_t hc05_rx_buffer[32];

volatile bool telemetria_libre = true;			// Estado del canal de comunicacion de la telemetria
volatile bool ow_operacion_completa = false;	// El driver del sensor terminó de leer la temperatura
bool primera_medicion_valida = false;			// Estado de la primera medicion valida

volatile float32_t temperatura_objetivo = 0.0f;		// Temperatura objetivo
volatile float32_t temperatura_actual = 0.0f;		// Temperatura actual
volatile float32_t temperatura_filtrada;			// Temperatura filtrada

volatile bool sistema_activo = false;	// El boton azul habilita el control, la telemetria y la pantalla

// Parametros del controlador
float32_t Kp = KP_INIT;
float32_t Ki = KI_INIT;
float32_t Kd = KD_INIT;

volatile float32_t integral_acumulada = 0.0f;
float32_t temperatura_rapida_previa = 0.0f;
float32_t temperatura_rapida = 0.0f;
float32_t pendiente_filtrada = 0.0f;
float32_t pwm_aplicado = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart);
void enviar_telemetria_bt_y_pc(float32_t temperatura);
void ds18_done_cb(ow_err_t error);

static void iniciar_display();
static void iniciar_sensor(ds18b20_t *sensor);
static void tarea_boton(uint32_t tiempo_actual);
static bool tarea_sensor(uint32_t tiempo_actual);
static void procesar_muestra(void);
static void tarea_control(void);
static void tarea_pantalla(void);
static void controlador_reset(void);
static void calentador_set_pwm(float32_t pwm);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DMA_Init();
  MX_TIM6_Init();
  MX_USART2_UART_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM14_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  iniciar_display();
  iniciar_sensor(&ds18_sensor);

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED2);

  /* Initialize User push-button without interrupt mode. */
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_GPIO);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0); // Calentador apagado por defecto
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);	// Habilitar la acción de control por PWM

  HAL_UARTEx_ReceiveToIdle_DMA(&huart3, (uint8_t*)hc05_rx_buffer, sizeof(hc05_rx_buffer)); // Habilitar recepcion de entrada del usuario por bluetooth
  __HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT); // Desactivar interrupción del DMA para transferencias a la mitad

  while (1)
  {
	  uint32_t tiempo_actual = HAL_GetTick();	// Obtener el tiempo actual

	  tarea_boton(tiempo_actual);	// Comprobar si se presionó el botón de habilitación

	  // Comprobar si el sensor
	  if(tarea_sensor(tiempo_actual) && primera_medicion_valida){

		  tarea_control();
		  tarea_pantalla();
		  HAL_GPIO_TogglePin(LED2_GPIO_PORT, LED2_PIN);
		  enviar_telemetria_bt_y_pc(temperatura_filtrada);
	  }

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){

	if(htim->Instance == TIM6){
		ow_callback(&ds18_sensor.ow);
	}
}

void ds18_done_cb(ow_err_t error){

	if(error == OW_ERR_NONE){

		ow_operacion_completa = true;
	}
}

/**
 * @brief Analiza los mensajes recibidos por bluetooth para encender/apagar
 * el sistema y/o actualizar el valor de temperatura objetivo.
 *
 * - Si se recibe una 'N', se reincia el controlador y se activa el sistema
 *
 * - Si se recibe una 'F', se desactiva el sistema
 *
 * - Si se recibe una 'S' seguida de un numero (e.g. S60), se extrae el valor numerico
 * y se actualiza el valor objetivo del controlador.
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){

	if(huart->Instance == USART3){

		if(hc05_rx_buffer[0] == 'N' && !sistema_activo){

			controlador_reset();
			sistema_activo = true;

		}else if(hc05_rx_buffer[0] == 'F' && sistema_activo){

			sistema_activo = false;
			temperatura_objetivo = 0.0f;
			calentador_set_pwm(PWM_MIN);
		}

		if(hc05_rx_buffer[0] == 'S'){

			char* endptr;

			float32_t valor_extraido = (float32_t)strtof((char*)&hc05_rx_buffer[1], &endptr);

			if(endptr != (char*)&hc05_rx_buffer[1]){

				if(valor_extraido < 0.0f){

					temperatura_objetivo = 0.00f;

				}else if(valor_extraido > 90.0f){

					temperatura_objetivo = 90.00f;

				}else{

					temperatura_objetivo = valor_extraido;
				}

				integral_acumulada = 0.0f;
			}
		}

		memset(hc05_rx_buffer, 0, sizeof(hc05_rx_buffer));
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3, hc05_rx_buffer, sizeof(hc05_rx_buffer));
		__HAL_DMA_DISABLE_IT(&hdma_usart3_rx, DMA_IT_HT);
	}
}

/**
 * @brief Comprueba si cualquiera de los dos canales de telemetría está libre
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart){

	// Cualquiera de los dos canales libera el envio del proximo periodo
	if(huart->Instance == USART2 || huart->Instance == USART3){

		telemetria_libre = true;
	}
}

/**
 * @brief Gestiona la telemetría entre la computadora y el bluetooth
 *
 * - Comprueba si el sistema está activo y si se ha realizado una medición válida
 * para comenzar a transmitir
 *
 * - Comprueba si la vía de transmisión de la telemetría está disponible
 *
 * - Si la telemetría está libre, envía el valor actual de temperatura
 * por el puerto serial a la computadora.
 *
 * - Si la telemetría está libre, envía el valor actual de temperatura y el
 * valor objetivo registrado, a través del puerto serial correspondiente
 * al bluetooth.
 */
void enviar_telemetria_bt_y_pc(float32_t temperatura){

	// Enviar solo si el sistema está activo y con una primera medicion valida
	if (!(primera_medicion_valida && sistema_activo)) {
		return;
	}

	// Una transmision por periodo: esperar a que termine la anterior
	if (!telemetria_libre) {
		return;
	}

	telemetria_libre = false;

	bool transmitiendo = false;

	// Telemetría pc
	if (huart2.gState == HAL_UART_STATE_READY) {

		int len = snprintf(pc_buffer, sizeof(pc_buffer), "%.2f\n", temperatura);

		if (len > 0) {

			HAL_UART_Transmit_DMA(&huart2, (uint8_t*)pc_buffer, (uint16_t)len);
			transmitiendo = true;
		}
	}

	// Telemetría bluetooth
	if (huart3.gState == HAL_UART_STATE_READY) {

		int len = snprintf(hc05_tx_buffer, sizeof(hc05_tx_buffer),
				"*T%.2f\n*O%.2f\n", temperatura, temperatura_objetivo);

		if (len > 0) {

			HAL_UART_Transmit_DMA(&huart3, (uint8_t*)hc05_tx_buffer, (uint16_t)len);
			transmitiendo = true;
		}
	}

	// Si ningun canal transmite se libera el canal de datos
	if (!transmitiendo) {
		telemetria_libre = true;
	}
}

/**
 * @brief Dibuja los elementos estáticos de la interfaz gráfica
 *
 */
static void iniciar_display(){

	snprintf(screen_buffer, sizeof(screen_buffer), "Monitor de control");

	ST7735_Init();
	ST7735_FillScreenFast(ST7735_BLACK);
	ST7735_WriteString(pos_titulo_x, pos_titulo_y, screen_buffer, Font_7x10, ST7735_WHITE, ST7735_BLACK);
	ST7735_FillRectangleFast(pos_izquierda_x, pos_separador_y, ST7735_WIDTH, grosor_separador, ST7735_YELLOW);

	ST7735_WriteString(pos_izquierda_x, pos_etiqueta_temp_y, "Temperatura:", Font_11x18, ST7735_CYAN, ST7735_BLACK);
	ST7735_FillRectangleFast(pos_marca_unidad_x, pos_valor_temp_y, ancho_marca_unidad, alto_marca_unidad, ST7735_YELLOW);
	ST7735_WriteString(pos_letra_unidad_x, pos_valor_temp_y, "C", Font_11x18, ST7735_CYAN, ST7735_BLACK);

	ST7735_WriteString(pos_izquierda_x, pos_etiqueta_obj_y, "Objetivo:", Font_11x18, ST7735_YELLOW, ST7735_BLACK);
	ST7735_FillRectangleFast(pos_marca_unidad_x, pos_valor_obj_y, ancho_marca_unidad, alto_marca_unidad, ST7735_YELLOW);
	ST7735_WriteString(pos_letra_unidad_x, pos_valor_obj_y, "C", Font_11x18, ST7735_YELLOW, ST7735_BLACK);
}

/**
 * @brief Inicialización y configuración del sensor ds18b20
 *
 * Asigna el pin correspondiente para la señal de datos del sensor
 * ds18b20, así como el temporizador de interrupción que emplea
 * el driver ONE-WIRE para gestionar los comandos de funcionamiento
 *
 * @param sensor Instancia del sensor ds18b20
 */
static void iniciar_sensor(ds18b20_t *sensor){

	ow_init_t ow_init_struct = {
			.tim_handle = &htim6,
			.gpio = GPIOB,
			.pin = GPIO_PIN_15,
			.tim_cb = NULL,
			.done_cb = ds18_done_cb,
			.rom_id_filter = 0
	};

	HAL_TIM_Base_Start_IT(&htim6);
	ds18b20_init(sensor, &ow_init_struct);
	ds18b20_update_rom_id(sensor);
	while (ds18b20_is_busy(sensor));

	// Configuracion de resolucion
	ds18b20_config_t ds18_conf = {
			.alarm_high = 85,
			.alarm_low = -5,
			.cnv_bit = DS18B20_CNV_BIT_12
	};

	ds18b20_conf(sensor, &ds18_conf);
	while (ds18b20_is_busy(sensor));
}

/**
 * @brief Proceso de activación/desactivación del sistema mediante botón
 *
 * Comprueba si el botón de activación del sistema ha sido presionado.
 *
 * - Si el botón no se ha presionado, se termina la comprobación
 *
 * - Si se detecta una pulsación, se comprueba si fue realizada por el usuario
 * mediante el filtro de antirrebote, si no han pasado más de 300ms a partir de
 * la última pulsación se descarta y se finaliza el chequeo.
 *
 * - Si se detecta una pulsación legítima, se guarda el instante de tiempo en que se
 * produjo esta misma y se activa o desactiva el sistema.
 */
static void tarea_boton(uint32_t tiempo_actual)
{
	static uint32_t ultima_pulsacion = 0;	// antirrebote

	if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) != GPIO_PIN_RESET) {
		return;
	}

	if ((tiempo_actual - ultima_pulsacion) <= FILTRO_ANTIRREBOTE_MS) {
		return;
	}

	ultima_pulsacion = tiempo_actual;

	if (!sistema_activo) {

		controlador_reset();
		sistema_activo = true;

	} else {

		sistema_activo = false;
		temperatura_objetivo = 0.0f;
		calentador_set_pwm(PWM_MIN);
	}
}

/**
 * @brief Máquina de estados para la operación del sensor de temperatura
 *
 * - Comprueba si ha transcurrido 1s entre el tiempo actual y la última petición
 * de lectura de temperatura
 *
 * - Si ha transcurrido un periodo de muestreo y el sensor se encuentra libre,
 * se solicita una nueva conversión de temperatura mediante el ADC de 12 bits
 * integrado en el sensor y se establece el estado de la
 * máquina de estados en CONVIRTIENDO.
 *
 * - Si el sensor ha terminado de realizar la conversión, se envía el comando para
 * leer la conversión realizada que se encuentra en la memoria del sensor y se
 * establece el estado de la máquina de estados en LEYENDO.
 *
 * - Si el sensor ha terminado de leer la lectura de temperatura en memoria, se
 * ejecuta la función para procesar la información y se establece el estado de la
 * máquina de estados en REPOSO para mantenerse a la espera de una nueva solicitud.
 */
static bool tarea_sensor(uint32_t tiempo_actual){

	static uint32_t tiempo_ultima_conversion = 0;

	// Pedir una conversion por periodo de muestreo si el bus esta libre
	if (tiempo_actual - tiempo_ultima_conversion >= PERIODO_MUESTREO_MS) {

		tiempo_ultima_conversion = tiempo_actual;

		if (!ds18b20_is_busy(&ds18_sensor)) {

			ds18b20_cnv(&ds18_sensor);
			sensor_state = SENSOR_CONVIRTIENDO;
		}
	}

	// Conversion terminada: leer la conversion de la memoria del sensor
	if (sensor_state == SENSOR_CONVIRTIENDO
			&& ds18b20_is_cnv_done(&ds18_sensor)
			&& !ds18b20_is_busy(&ds18_sensor)) {

		ow_operacion_completa = 0;	// descartar el aviso de la conversion
		ds18b20_req_read(&ds18_sensor, 0);
		sensor_state = SENSOR_LEYENDO;
	}

	// Lectura terminada: procesar la muestra
	if (ow_operacion_completa) {

		ow_operacion_completa = 0;

		if (sensor_state == SENSOR_LEYENDO) {

			procesar_muestra();
			sensor_state = SENSOR_REPOSO;
			return true;
		}
	}

	return false;
}

/**
 * @brief Almacena, convierte, y procesa la lectura en grados centígrados del sensor
 * de temperatura.
 *
 * -Almacena en una variable de tipo entero el valor de temperatura
 * (e.g. 1025 = 10.25°C)
 *
 * - Convierte la temperatura entera a decimal dividiendo por 100.0 y la
 * almacena en una variable de tipo flotante.
 *
 * - Si aún no se realizaba la primera medición válida se realiza la comprobación
 * para saber si ya ha sido realizada. En caso de que la temperatura sea válida, se
 * inicializan todas las variables que almacenan copias de la temperatura, con la
 * temperatura actual y se establece como verdadera la bandera de primera medición.
 *
 * - Si la primera medición ya había sido realizada, se aplica un filtro de
 * promedio móvil exponencial (EMA) que suaviza el ruido para la temperatura que se
 * envía al control PI y a la pantalla.
 *
 * - Se mantiene una segunda versión de la temperatura, filtrada con un EMA más
 * rápido, que alimenta la acción derivativa. Sobre ella se calcula la
 * velocidad de cambio de la temperatura y se filtra una segunda vez para atenuar el
 * ruido que amplifica la derivación [sqrt(2)]. El resultado se utiliza para
 * calcular la acción derivativa corrrespondiente, la cual permite frenar la
 * velocidad de respuesta del sistema para evitar sobreimpulso.
 *
 */
static void procesar_muestra(void)
{
	int16_t temperatura_cruda = ds18b20_read_c(&ds18_sensor);
	temperatura_actual = (float32_t)temperatura_cruda / 100.0f;

	// Primera lectura valida
	if (primera_medicion_valida == false) {

		if (temperatura_actual != TEMP_ENCENDIDO_SENSOR
				&& temperatura_actual != TEMP_INVALIDA_CERO) {

			temperatura_filtrada = temperatura_actual;

			// Inicializar el derivador la primera medida
			temperatura_rapida = temperatura_actual;
			temperatura_rapida_previa = temperatura_actual;
			pendiente_filtrada = 0.0f;

			primera_medicion_valida = true;
		}

	} else {

		// Filtro de la temperatura para el control PI y el display
		temperatura_filtrada = ALPHA_FILTRO_PI * temperatura_actual
				+ (1.0f - ALPHA_FILTRO_PI) * temperatura_filtrada;
	}

	// Filtro de la temperatura para el derivador
	temperatura_rapida = ALPHA_TEMPERATURA_RAPIDA * temperatura_actual
			+ (1.0f - ALPHA_TEMPERATURA_RAPIDA) * temperatura_rapida;

	// Cálculo de la velocidad de cambio de la temperatura
	float32_t pendiente_cruda = temperatura_rapida - temperatura_rapida_previa;

	// Filtro de la velocidad de cambio de la temperatura
	pendiente_filtrada = ALPHA_PENDIENTE * pendiente_cruda
			+ (1.0f - ALPHA_PENDIENTE) * pendiente_filtrada;

	temperatura_rapida_previa = temperatura_rapida;
}

/**
 * @brief Reinicio de las variables empleadas por el control PI-D
 *
 * Permite reiniciar las variables correspondientes al
 * acumulador de error integral, la velocidad de cambio
 * de la temperatura, y las variables que tienen la copia de la
 * temperatura para alimentar la acción derivativa.
 */
static void controlador_reset(void)
{
	integral_acumulada = 0.0f;
	pendiente_filtrada = 0.0f;
	temperatura_rapida = temperatura_actual;
	temperatura_rapida_previa = temperatura_rapida;
}


/**
 *
 * @brief Implementación del controlador PI-D
 *
 * - Calcula el error entre la temperatura objetivo y la temperatura actual filtrada
 *
 * - Calcula la acción proporcional
 *
 * - Calcula la acción integral mediante una banda de integración
 *
 * - Calcula la acción derivativa
 *
 * - Calcula la señal de control como control = P + I - D
 *
 * - Implementa la lógica para comprobar si la señal de control está dentro de los
 * límites físicos del PWM (0 a 100%) y evita que se acumule el error integral
 * cuando el actuador está saturado.
 *
 * - Aplica la señal de control
 */
static void tarea_control(void)
{
	if (!sistema_activo) {

		calentador_set_pwm(PWM_MIN);
		return;
	}

	// Calculo del error
	float32_t error = temperatura_objetivo - temperatura_filtrada;

	// Accion proporcional
	float32_t P = Kp * error;


	// Accion integral con banda de integracion
	/*
	 * Para asegurarse que la acción integral no acumule
	 * error de manera masiva desde que se selecciona una
	 * temperatura objetivo, se delimitó su acción para que solo
	 * comience a acumular el error cuando se encuentra dentro de una
	 * banda cercana al objetivo.
	 *
	 * Se seleccionó una banda de 12°C ya que en este punto se logró
	 * reducir el sobreimpulso al mínimo deseado sin comprometer la
	 * velocidad de respuesta del sistema. Si se aumenta el ancho de la
	 * banda, el sobreimpulso aumenta y el tiempo de subida disminuye,
	 * si se reduce el ancho de la banda, el sobreimpulso disminuye pero
	 * el sistema se vuelve más lento.
	 */
	float32_t integral_candidata = integral_acumulada;
	if (fabsf(error) < BANDA_INTEGRACION) {
		integral_candidata += error;
	}

	// Limitar la contribucion integral maxima
	/*
	 * Para evitar que el error acumulado por la acción integral
	 * provoque un sobreimpulso indeseado en la respuesta,
	 * se limitó el PWM que puede aportar a la señal de control.
	 *
	 * Se seleccionó un PWM de 40% en realación al PWM que necesita
	 * el calentador para mantener una temperatura de 60°C en
	 * estado estable, el cual se encontraba entre 20% y 30%, por lo
	 * que se añadió un margen de +10% respecto de este.
	 *  */
	float32_t max_integral = MAX_PWM_INTEGRAL / Ki;
	if (integral_candidata > max_integral) {
		integral_candidata = max_integral;
	} else if (integral_candidata < 0.0f) {
		integral_candidata = 0.0f;
	}

	float32_t I = Ki * integral_candidata;

	// Cálculo de la acción derivativa
	float32_t D = Kd * pendiente_filtrada;


	// Cálculo de la señal de control
	float32_t control_pwm = P + I - D;

	/* --------------------------------------
	 * Lógica de anti-saturación del actuador
	 *
	 * - Limitar la señal de control
	 *  pwm a los limites fisicos del actuador, 0 a 100 %.
	 *
	 * - Se decide si el incremento del integrador
	 *  se confirma o se descarta. Solo se confirma cuando
	 *  no empuja la salida mas alla de la saturacion.
	 *
	 * - El integrador nunca acumula error mientras el
	 *  actuador esta saturado
	 */
	if (control_pwm >= PWM_MAX) {

		control_pwm = PWM_MAX;

		if (error < 0.0f) {
			integral_acumulada = integral_candidata;
		}

	} else if (control_pwm <= PWM_MIN) {

		control_pwm = PWM_MIN;

		if (error > 0.0f) {
			integral_acumulada = integral_candidata;
		}

	} else {

		integral_acumulada = integral_candidata;
	}

	calentador_set_pwm(control_pwm);
}

/**
 * @brief Actualiza el valor del ciclo de trabajo del PWM para
 * la señal de control
 *
 * - Comprueba si el PWM se encuentra dentro de los límites físicos
 * y lo acota en caso de que no lo esté.
 *
 * - Almacena el valor del pwm aplicado para posteriormente mostrarlo
 * en la pantalla.
 *
 * - Actualiza la salida del PWM con el nuevo valor de la señal de control.
 */
static void calentador_set_pwm(float32_t pwm){


	if (pwm < PWM_MIN) {
		pwm = PWM_MIN;
	} else if (pwm > PWM_MAX) {
		pwm = PWM_MAX;
	}

	pwm_aplicado = pwm;

	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1,
			(uint32_t)(pwm * PWM_CUENTAS_POR_PORCENTAJE));
}

/**
 * @brief Actualiza el valor de temperatura actual y el valor objetivo en la pantalla
 *
 * Muestra si el sistema está apagado o si está encendido junto al valor del PWM
 * aplicado en el momento.
 *
 * Actualiza los valores de temperatura en la pantalla
 */
static void tarea_pantalla(void)
{
	snprintf(txt_tempC, sizeof(txt_tempC), "%.2f ", temperatura_filtrada);
	snprintf(txt_targetT, sizeof(txt_targetT), "%.2f", temperatura_objetivo);

	if (sistema_activo) {

		snprintf(txt_ctrl_state, sizeof(txt_ctrl_state), "On(PWM: %.2f)           ", pwm_aplicado);
		ST7735_WriteString(pos_izquierda_x, pos_estado_y, txt_ctrl_state,
				Font_7x10, ST7735_GREEN, ST7735_BLACK);

	} else {

		snprintf(txt_ctrl_state, sizeof(txt_ctrl_state), "Off            ");
		ST7735_WriteString(pos_izquierda_x, pos_estado_y, txt_ctrl_state,
				Font_7x10, ST7735_RED, ST7735_BLACK);
	}

	ST7735_WriteString(pos_valor_x, pos_valor_temp_y, txt_tempC,
			Font_11x18, ST7735_WHITE, ST7735_BLACK);
	ST7735_WriteString(pos_valor_x, pos_valor_obj_y, txt_targetT,
			Font_11x18, ST7735_WHITE, ST7735_BLACK);
}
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
