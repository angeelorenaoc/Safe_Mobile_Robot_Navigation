/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/int32.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/float64_multi_array.h>
#include <std_msgs/msg/bool.h>
#include <stdbool.h>
#include "kalman_filter.h"
#include "tim.h"
#include "robot.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
extern UART_HandleTypeDef huart2;
extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_hadc1;


bool cubemx_transport_open(struct uxrCustomTransport * transport);
bool cubemx_transport_close(struct uxrCustomTransport * transport);
size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

void * microros_allocate(size_t size, void * state);
void microros_deallocate(void * pointer, void * state);
void * microros_reallocate(void * pointer, size_t size, void * state);
void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);
static void control(float u, TIM_HandleTypeDef *htim);
static void Forward(float Duty, TIM_HandleTypeDef *htim);
static void Backward(float Duty, TIM_HandleTypeDef *htim);

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}

void error_loop(){
	while(1) {
	        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); // Parpadeo rápido = ERROR
	        HAL_Delay(100);
	    }
}
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
rcl_node_t node;
rcl_publisher_t publisher;
rcl_publisher_t pub_torque;
rcl_publisher_t pub_angle;
rcl_publisher_t pub_control;
rcl_subscription_t subscriber;
rcl_subscription_t subs_reset;
rclc_support_t support;
rcl_allocator_t allocator;
rclc_executor_t executor;

//std_msgs__msg__Int32 pub_msg;
std_msgs__msg__Float64MultiArray pub_odom, pub_tor, pub_ang, pub_u;
std_msgs__msg__Float64MultiArray sub_msg;
std_msgs__msg__Bool sub_reset;

extern uint16_t pot1;
extern uint16_t pot2;
extern uint16_t rawvalues[2];
extern uint8_t adc_ready;
extern char msg[20];
extern double taul;
extern double taur;
extern bool init;
float Km = 0.0285*2;
float I_MAX = 2;
int estado = 1;
float t = 0;

extern float Aangle, Bangle, Apast_angle, Bpast_angle;


// Relación Voltaje - Corriente
float ginv = 0.331627431, V_off = 4.706, gres = 0.218181818;

extern int32_t Acount_total, Bcount_total;
extern float i_l, i_r;
extern float i_refl, i_refr;
//uint8_t convCompleted = 0;
float errorl = 0, errorr = 0, pwml = 0, pwmr = 0, vcl = 0, vcr = 0, d_max = 1000.0, va = 12;
extern KalmanFilter_t kalman;
extern RobotKinematics cacarro;
extern float i_hatl, i_hatr;
float Kpl = 10, Kpr = 10, Ki = 0, integral_l = 0, integral_r = 0;

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);
void subscription_callback(const void *msgin) {

  const std_msgs__msg__Float64MultiArray * msg = (const std_msgs__msg__Float64MultiArray *)msgin;
  if (msg->data.size >= 2)
      {
          taul = msg->data.data[0];
          taur = msg->data.data[1];

          if (taul > 0.0)
          {
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
          }
          else
          {
              HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
          }
      }
}

void reset_callback(const void *msgin)
{
    const std_msgs__msg__Bool *reset = (const std_msgs__msg__Bool *)msgin;

    if(reset->data)
    {
        NVIC_SystemReset();
    }
}

static void control(float u, TIM_HandleTypeDef *htim)
{
    if (htim == &htim3)
    {
        if (u >= 999)
        {
            Forward(999, &htim3);
        }
        else if (u <= -999)
        {
            Backward(999, &htim3);
        }
        else if (u >= 0 && u < 999)
        {
            Forward(u, &htim3);
        }
        else if (u > -999 && u < 0)
        {
            Backward(-u, &htim3);
        }
    }
    if (htim == &htim5)
    {
        if (u >= 999)
        {
            Forward(999, &htim5);
        }
        else if (u <= -999)
        {
            Backward(999, &htim5);
        }
        else if (u >= 0 && u < 999)
        {
            Forward(u, &htim5);
        }
        else if (u > -999 && u < 0)
        {
            Backward(-u, &htim5);
        }
    }
}

static void Forward(float Duty, TIM_HandleTypeDef *htim)
{
    if (htim == &htim3)
    {
        htim3.Instance->CCR2 = 0;
        htim3.Instance->CCR1 = Duty; // Motor A
    }
    if (htim == &htim5)
    {
        htim5.Instance->CCR1 = 0;
        htim5.Instance->CCR2 = Duty; // Motor B
    }
}

static void Backward(float Duty, TIM_HandleTypeDef *htim)
{
    if (htim == &htim3)
    {
        htim3.Instance->CCR1 = 0;
        htim3.Instance->CCR2 = Duty;
    }
    if (htim == &htim5)
    {
        htim5.Instance->CCR2 = 0;
        htim5.Instance->CCR1 = Duty;
    }
}

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 3000 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void error_loop(void);
void subscription_callback(const void * msgin);
void reset_callback(const void *msgin);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
	// micro-ROS configuration
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

	  rmw_uros_set_custom_transport(
	    true,
	    (void *) &huart2,
	    cubemx_transport_open,
	    cubemx_transport_close,
	    cubemx_transport_write,
	    cubemx_transport_read);

	  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
	  freeRTOS_allocator.allocate = microros_allocate;
	  freeRTOS_allocator.deallocate = microros_deallocate;
	  freeRTOS_allocator.reallocate = microros_reallocate;
	  freeRTOS_allocator.zero_allocate =  microros_zero_allocate;

	  if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
	      printf("Error on default allocators (line %d)\n", __LINE__);
	  }

	  // micro-ROS app

	  allocator = rcl_get_default_allocator();

	     //create init_options
	RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

	// create node
	RCCHECK(rclc_node_init_default(&node,
									"tau_node",
									"",
									&support));

	/* publisher */
	RCCHECK(rclc_publisher_init_default(
	    &pub_torque,
	    &node,
	    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
	    "torque_motor"));

	RCCHECK(rclc_publisher_init_default(
		    &pub_angle,
		    &node,
		    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
		    "encoder"));

	RCCHECK(rclc_publisher_init_default(
			    &pub_control,
			    &node,
			    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
			    "signal_control"));

	RCCHECK(rclc_publisher_init_default(
		    &publisher,
		    &node,
		    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
		    "Odometria"));

	pub_odom.data.data = malloc(sizeof(double) * 5);
	pub_odom.data.size = 5;
	pub_odom.data.capacity = 5;

	pub_tor.data.data = malloc(sizeof(double) * 2);
	pub_tor.data.size = 2;
	pub_tor.data.capacity = 2;

	pub_ang.data.data = malloc(sizeof(double) * 2);
	pub_ang.data.size = 2;
	pub_ang.data.capacity = 2;

	pub_u.data.data = malloc(sizeof(double) * 2);
	pub_u.data.size = 2;
	pub_u.data.capacity = 2;

	// create subscriber
	RCCHECK(rclc_subscription_init_default(
		  &subscriber,
		  &node,
		  ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
		  "tau_control"));

	RCCHECK(rclc_subscription_init_default(
		  &subs_reset,
		  &node,
		  ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
		  "reset"));

	sub_msg.data.data = malloc(sizeof(double) * 2);
	sub_msg.data.size = 2;
	sub_msg.data.capacity = 2;

	// create executor
	RCCHECK(rclc_executor_init(&executor,
			&support.context,
			2,
			&allocator));
	RCCHECK(rclc_executor_add_subscription(
	    &executor,
	    &subscriber,
	    &sub_msg,
	    &subscription_callback,
	    ON_NEW_DATA));

	RCCHECK(rclc_executor_add_subscription(
	    &executor,
	    &subs_reset,
	    &sub_reset,
	    &reset_callback,
	    ON_NEW_DATA));


	for(;;)
		{
		rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));

		float W_left, W_right;
		W_left = (Aangle - Apast_angle) / 0.001;
		Apast_angle = Aangle;

		W_right = (Bangle - Bpast_angle) / 0.001;
		Bpast_angle = Bangle;

		RobotKinematics_Update(&cacarro, Aangle, Bangle, 0.001);
		i_hatl = KalmanFilter_Update(&kalman, i_l, W_left);
		i_hatr = KalmanFilter_Update(&kalman, i_r, W_right);

		i_refl = taul/Km;
		errorl = i_refl - i_hatl;
		i_refr = taur/Km;
		errorr = i_refr - i_hatr;

		integral_l += errorl * 0.001f;
		integral_r += errorr * 0.001f;

		if(integral_l > I_MAX) integral_l = I_MAX;
		if(integral_l < -I_MAX) integral_l = -I_MAX;

		if(integral_r > I_MAX) integral_r = I_MAX;
		if(integral_r < -I_MAX) integral_r = -I_MAX;

		vcl = Kpl * errorl + Ki*integral_l;
		vcr = Kpr * errorr + Ki*integral_r;

		if(vcl > va) vcl = va;
		if(vcl < -va) vcl = -va;

		if(vcr > va) vcr = va;
		if(vcr < -va) vcr = -va;

		pwml = (vcl*d_max)/va;
		pwmr = (vcr*d_max)/va;

		if(pwml > d_max) pwml = d_max;
		if(pwml < -d_max) pwml = -d_max;

		if(pwmr > d_max) pwmr = d_max;
		if(pwmr < -d_max) pwmr = -d_max;

		if(pwmr > 0) pwmr = pwmr + 60.0;
		if(pwml > 0) pwml = pwml + 50.0;

		control(pwml, &htim3);
		control(pwmr, &htim5);

		if(adc_ready)
			{
				adc_ready = 0;
				pot1 = (uint16_t)rawvalues[0];
				pot2 = (uint16_t)rawvalues[1];

				i_l = (pot1*(3.3/(4095*gres)) - V_off)*(2/(3.6*ginv));
				i_r = (pot2*(3.3/(4095*gres)) - V_off)*(2/(3.6*ginv));

				pub_odom.data.data[0] = cacarro.x;
				pub_odom.data.data[1] = cacarro.y;
				pub_odom.data.data[2] = cacarro.theta;
				pub_odom.data.data[3] = cacarro.Vc;
				pub_odom.data.data[4] = cacarro.Wc;

				RCSOFTCHECK(rcl_publish(&publisher, &pub_odom, NULL));

				float tor_left, tor_right;

				tor_left = i_l*Km;
				tor_right = i_r*Km;
				pub_tor.data.data[0] = tor_left;
				pub_tor.data.data[1] = tor_right;

				RCSOFTCHECK(rcl_publish(&pub_torque, &pub_tor, NULL));

				pub_ang.data.data[0] = Aangle;
				pub_ang.data.data[1] = Bangle;

				RCSOFTCHECK(rcl_publish(&pub_angle, &pub_ang, NULL));

				float dutyl, dutyr;
				dutyl = pwml; dutyr = pwmr;
				pub_u.data.data[0] = dutyl;
				pub_u.data.data[1] = dutyr;

				//RCSOFTCHECK(rcl_publish(&pub_control, &pub_u, NULL));

			}


		//osDelay(50);
		}

  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim2) // Encoder B
    {
        static uint16_t lastB = 0;
        uint16_t nowB = __HAL_TIM_GET_COUNTER(htim);
        int16_t deltaB = (int16_t)(nowB - lastB);
        Bcount_total += deltaB;
        lastB = nowB;

        Bangle = 2.0f * 3.1416f * Bcount_total / 383.6f;
    }

    if (htim == &htim4) // Encoder A
    {
        static uint16_t lastA = 0;
        uint16_t nowA = __HAL_TIM_GET_COUNTER(htim);
        int16_t deltaA = (int16_t)(nowA - lastA);
        Acount_total += deltaA;
        lastA = nowA;

        Aangle = (-2.0f * 3.1416f * Acount_total) / 383.6f;
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim14)
    {

        if (t <= 2)
        { // SEPARAR TIEMPOS DE ESPERA, VAR GLOBAL
            t += 0.001;
        }
        else
        {
            if (estado < 4)
            {
                estado += 1;
                t = 0;
            }
            else{
            	estado =0 ;
            }
        }
    }
}
/* USER CODE END Application */

