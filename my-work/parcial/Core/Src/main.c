/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Andres Felipe Sabogal Gonzalez
 * @brief          : Parcial - Taller V. Black Pill a 100 MHz con MCO1 configurable, consola
 *                   de comandos por USART2 con DMA, acelerometro MPU-6050 muestreado a 1 kHz
 *                   por su pin INT, pantalla OLED SSD1306 por I2C con DMA, reloj DS1307
 *                   (Tiny RTC) y cinta WS2812B manejada por SPI con DMA,
 *                   organizado como una Maquina de Estados Finitos (FSM)
 * @date           : Diciembre de 2026
 ******************************************************************************
 *
 * ===================== HARDWARE ===================== *
 *
 * - MCU: STM32F411CEU6 en placa Black Pill, programada por SWD con un ST-LINK V2
 * - Alimentacion: 3V3 entregado por el ST-LINK V2 (medido en 2.95 V) para la placa y la OLED;
 *   5 V del adaptador USB-TTL para la cinta, el Tiny RTC y el modulo del MPU-6050.
 *   Todas las tierras unidas en un solo riel de GND.
 * - Reloj: cristal HSE de 25 MHz + PLL a 100 MHz. El HSI de 16 MHz queda encendido y el
 *   cristal LSE de 32.768 kHz (PC14/PC15) se enciende aparte, solo para verlo por MCO1
 * - Boton de reset: boton NRST de la Black Pill, disponible en cualquier momento
 *
 *** Timers usados:
 * - Timer_A = TIM10: blinky del LED de estado cada 250 ms, por interrupcion
 * - Timer_B = TIM11: tick de 50 ms que marca el ritmo de la cinta, la OLED y el RTC
 *
 *** Mapeo de pines (AF segun la tabla 9 del datasheet del STM32F411):
 ** LED DE ESTADO: PC13, LED de la placa, activo en bajo (lo cambia TIM10)
 ** USART2 - AF07 (adaptador USB-TTL, /dev/ttyUSB0):
 * - TX -> PA2 (va al RXD del adaptador)    - RX -> PA3 (va al TXD del adaptador)
 ** MCO1 - AF00: PA8, salida de reloj que se mide con el osciloscopio
 ** I2C1 - AF04 (bus de 3.3 V, 400 kHz): SCL -> PB6, SDA -> PB7
 * - MPU-6050 (direccion 0x68) y OLED SSD1306 128x64 (direccion 0x3C)
 ** INT DEL MPU-6050: PB0, EXTI0, flanco de subida
 ** I2C2 (bus de 5 V, 100 kHz): SCL -> PB10 (AF04), SDA -> PB3 (AF09)
 * - Solo el DS1307 del Tiny RTC (direccion 0x68, la misma del MPU: por eso va aparte)
 ** CINTA WS2812B - AF05: PB5 = SPI1_MOSI, open-drain con pull-up externo de 1 kohm a 5 V
 * - SCK, MISO y NSS de SPI1 no se sacan a ningun pin
 *
 * - MPU-6050 (GY-521): VCC a 5 V (trae regulador a 3.3 V), SCL a PB6, SDA a PB7, INT a PB0,
 *   AD0 a GND para la direccion 0x68. XDA y XCL sin conectar.
 * - OLED: VCC a 3V3 (sus pull-ups van a su VCC y comparte bus con el MPU), SCL a PB6, SDA a PB7.
 * - Tiny RTC: VCC a 5 V (el DS1307 pide 4.5 a 5.5 V), SCL a PB10, SDA a PB3. Sus pull-ups de
 *   4.7 kohm van a 5 V; PB3 y PB10 son FT (tabla 8 del datasheet), por eso lo aguantan.
 *   En los pines I2C no se activan pull-ups internos: los traen los modulos.
 * - Cinta: +5V y GND al riel, Din a PB5 y 1 kohm entre PB5 y 5 V. El WS2812B lee un 1 desde
 *   0.7 x 5 V = 3.5 V, que la placa (2.95 V) no alcanza; en open-drain el pull-up sube a 5 V.
 *
 * ===================== FUNCIONAMIENTO ===================== *
 *
 * - RELOJ: HSE 25 MHz / PLLM 25 = 1 MHz -> x PLLN 200 = 200 MHz (VCO) -> / PLLP 2 = 100 MHz.
 *   PLLQ = 4 (50 MHz, no se usa). AHB /1 = 100 MHz, APB1 /2 = 50 MHz (maximo de APB1),
 *   APB2 /1 = 100 MHz. Como APB1 divide, sus timers reciben 2 x PCLK1 = 100 MHz; los de APB2
 *   reciben PCLK2 = 100 MHz. A 100 MHz la Flash pide 3 estados de espera (FLASH_LATENCY_3)
 *   y el regulador debe ir en escala 1.
 * - MCO1 (PA8): arranca mostrando PLL / 4 = 25 MHz. Con los comandos se elige HSI (16 MHz),
 *   LSE (32.768 kHz), HSE (25 MHz) o PLL (100 MHz) y un preescaler de 1 a 5.
 * - TIM10 (APB2, 100 MHz): PSC 9999 -> 100 MHz / 10000 = 10 kHz (tick de 100 us).
 *   ARR 2499 -> 2500 ticks x 100 us = 250 ms. El cambio de PC13 va dentro del callback, asi el
 *   LED sigue parpadeando aunque el main se trabe.
 * - TIM11 (APB2, 100 MHz): PSC 9999 -> 10 kHz, ARR 499 -> 500 x 100 us = 50 ms.
 *   Cada tick pide una lectura del MPU (y con ella el modo nivel de la cinta) y cada 4 ticks
 *   (200 ms) lee el RTC y redibuja la OLED. Cada 20 ticks (1 s), si la OLED o el MPU no
 *   respondieron al arrancar, pide repetir su inicializacion.
 * - ARRANQUE DE LOS MODULOS: antes de configurar la OLED y el MPU se esperan 100 ms, el tiempo
 *   que piden el SSD1306 y el MPU-6050 despues de recibir alimentacion. Si el adaptador USB-TTL
 *   (5 V del MPU) se conecta despues del ST-Link, el modulo que fallo se reintenta cada 1 s
 *   hasta que responda; entonces queda presente (oled_ok / mpu_ok) y info lo muestra.
 * - USART2 (APB1, 50 MHz): 115200 8N1. RX por DMA1 Stream5 Canal 4 en dos bloques de 32 bytes
 *   que se alternan (ping-pong): la DMA entrega un bloque cuando se llena o cuando la linea
 *   queda en silencio (IDLE). TX por DMA1 Stream6 Canal 4: el programa escribe en una cola de
 *   1024 bytes y la FSM la copia a un segundo buffer que la DMA envia sin bloquear.
 * - I2C1 (APB1, 50 MHz): 400 kHz. RX por DMA1 Stream0 Canal 1, TX por DMA1 Stream7 Canal 1
 *   (tabla 27 del RM0383). Un cuadro de la OLED (1024 bytes) tarda ~23 ms y una lectura del
 *   MPU (6 bytes) ~0.3 ms. La bandera i2c1_ocupado evita lanzar dos transferencias a la vez.
 *   Recuperacion: si una transferencia falla (callback de error o un HAL que no devuelve OK)
 *   o la DMA no termina en 50 ms, se aborta todo, se reinicia el I2C1 desde el RCC, se hace un
 *   bus clear (hasta 9 pulsos en SCL hasta que el esclavo suelte SDA, y un STOP) y se vuelve a
 *   configurar I2C1 con su DMA. Si habia captura se cancela. No se escribe nada en la UART:
 *   cada recuperacion suma 1 a un contador (I2C1 y el modulo que usaba el bus) que muestra info.
 *   Un HAL_BUSY con el handle ocupado no es falla: la peticion se repite cuando el bus se libere.
 * - MPU-6050: DLPF de 184 Hz -> muestreo interno de 1 kHz, SMPLRT_DIV = 0 -> 1 kHz / (1 + 0).
 *   +-2 g -> 16384 cuentas por g. Cada muestra genera un pulso en INT (PB0).
 *   capture habilita EXTI0; cada INT levanta una bandera, la FSM lanza la lectura de 6 bytes
 *   por DMA y el callback avisa que llego. 512 muestras en arreglos int16_t por eje (el dato
 *   del sensor es de 16 bits con signo). Al final se informa cuanto duro (~512 ms a 1 kHz) y
 *   cuantos pulsos se perdieron. Durante la captura nadie mas usa I2C1.
 * - OLED SSD1306: framebuffer de 128 x 8 paginas = 1024 bytes; cada byte es una columna de
 *   8 pixeles. Fuente de 5x7 + 1 columna de espacio = 6 pixeles -> 21 caracteres x 8 lineas.
 * - DS1307 (I2C2, 100 kHz, bloqueante): registros 0x00 a 0x06 en BCD, formato de 24 h.
 *   El bit 7 del registro 0 (CH) detiene el oscilador. Si no responde solo se informa.
 * - CINTA WS2812B por SPI1 (APB2, 100 MHz): preescaler /16 -> 6.25 MHz -> 160 ns por bit SPI.
 *   Cada bit del WS2812B es un byte SPI: 0 = 0xC0 (320 ns alto, 960 ns bajo),
 *   1 = 0xF8 (800 ns alto, 480 ns bajo), periodo de 1.28 us (~781 kHz).
 *   4 LEDs x 24 bits (GRB, MSB primero) = 96 bytes, con 240 bytes en cero antes y 240 despues
 *   (240 x 1.28 us = 307 us > 280 us de reset). DMA2 Stream3 Canal 3 (tabla 28 del RM0383).
 *   Modo nivel: el eje (X o Y) con mayor |aceleracion| enciende 1 LED por cada 0.1 g
 *   (1638 cuentas) hasta 4. Derecha = verde, izquierda = rojo, adelante o atras = azul.
 *
 * ===================== FSM ===================== *
 *
 * Patron switch-case. Las ISR solo llaman al handler del HAL y los callbacks solo levantan una
 * bandera volatile (o llaman una funcion corta); get_next_event() convierte esas banderas en UN
 * evento y el while(1) nunca se bloquea. ESTADO_IDLE es el unico estado que lee eventos: cada
 * evento lo lleva a un estado que hace UNA tarea y vuelve a IDLE.
 *
 * Eventos (quien levanta la bandera):
 *   EV_NINGUNO          No hay banderas levantadas
 *   EV_RECUPERAR_I2C1   I2C1 fallo (i2c1_falla) o su DMA lleva mas de 50 ms sin terminar
 *   EV_DATO_MPU         I2C1 RX DMA: llegaron los 6 bytes del MPU (bandera_mpu_dato)
 *   EV_MPU_INT          EXTI0: el MPU tiene una muestra nueva (bandera_mpu_int), con I2C1 libre
 *   EV_UART_RX          USART2 RX DMA: hay un bloque recibido sin procesar (rx_listo)
 *   EV_TICK             TIM11: pasaron 50 ms (bandera_tick)
 *   EV_INICIAR_CAPTURA  Comando capture, ya anunciado en la OLED, con I2C1 libre
 *   EV_LEER_MPU         TICK pidio una lectura (mpu_pendiente), con I2C1 libre y sin captura
 *   EV_LEER_RTC         TICK pidio leer el RTC (rtc_pendiente), sin captura
 *   EV_REFRESCAR_OLED   LEER_RTC o un comando pidio redibujar (oled_pendiente), I2C1 libre
 *   EV_REINTENTAR       TICK pidio reintentar OLED o MPU (reintento_pendiente), I2C1 libre
 *   EV_ENVIAR_CINTA     Cambiaron los colores (cinta_pendiente) y el SPI esta libre
 *   EV_ENVIAR_UART      Hay texto en la cola de TX y la DMA de TX esta libre
 *   EV_ENVIAR_DUMP      El comando dump esta en curso y la cola de TX tiene espacio
 *   Prioridad si hay varios: RECUPERAR_I2C1 > DATO_MPU > MPU_INT > UART_RX > TICK > INICIAR_CAPTURA
 *                            > LEER_MPU > LEER_RTC > REFRESCAR_OLED
 *                            > REINTENTAR > ENVIAR_CINTA > ENVIAR_UART > ENVIAR_DUMP
 *
 * Estados:
 *   INICIO: configura perifericos, saluda por la UART y pasa a IDLE.
 *   IDLE: reposo; pide un evento a get_next_event() y salta al estado que lo atiende.
 *   PROCESAR_RX: pasa los bytes del bloque a la linea; con Enter va a EJECUTAR_COMANDO.
 *   EJECUTAR_COMANDO: parte la linea en palabras, ejecuta el comando y vuelve a IDLE.
 *   ENVIAR_UART: copia la cola de TX al buffer de la DMA, arranca el envio y vuelve a IDLE.
 *   ENVIAR_DUMP: escribe en la cola las lineas CSV que quepan y vuelve a IDLE.
 *   TICK: pide la lectura del MPU, cada 4 ticks la del RTC, cada 20 el reintento y vuelve a IDLE.
 *   LEER_MPU: lanza la lectura de 6 bytes por DMA y vuelve a IDLE.
 *   GUARDAR_DATO_MPU: arma X, Y, Z; si hay captura la guarda (al llegar a 512 va a
 *                     FIN_CAPTURA); si la cinta esta en nivel va a ACTUALIZAR_NIVEL.
 *   ACTUALIZAR_NIVEL: calcula la barra de la cinta segun la inclinacion y vuelve a IDLE.
 *   INICIAR_CAPTURA: reinicia contadores, habilita EXTI0 y vuelve a IDLE.
 *   FIN_CAPTURA: deshabilita EXTI0, informa duracion y perdidas y vuelve a IDLE.
 *   LEER_RTC: lee los 7 registros del DS1307, pide redibujar la OLED y vuelve a IDLE.
 *   REFRESCAR_OLED: dibuja la pantalla, lanza el cuadro por DMA y vuelve a IDLE.
 *   REINTENTAR: repite la inicializacion de la OLED y/o el MPU que fallaron y vuelve a IDLE.
 *   ENVIAR_CINTA: codifica los colores en bytes SPI, lanza la DMA y vuelve a IDLE.
 *   RECUPERAR_I2C1: aborta, hace el bus clear, reconfigura I2C1, cuenta y vuelve a IDLE.
 *   ERROR: estado invalido, vuelve a IDLE.
 *
 * ===================== COMANDOS UART ===================== *
 *
 * Terminal: screen /dev/ttyUSB0 115200. Cada comando termina con Enter; Backspace borra el ultimo caracter.
 *   help                     Lista los comandos
 *   info                     Frecuencias de SYSCLK, HCLK, PCLK1, PCLK2, MCO1, estado de modulos
 *                            y contadores de recuperaciones (I2C1, MPU, OLED, UART)
 *   mco <hsi|lse|hse|pll>    Fuente del MCO1; responde la frecuencia esperada en PA8
 *   mcodiv <1..5>            Preescaler del MCO1; responde la frecuencia esperada en PA8
 *   rtc                      Fecha, dia de la semana, hora y si el reloj corre o esta detenido
 *   settime <hh> <mm> <ss>   Ajusta la hora (24 h) y arranca el reloj
 *   setdate <dd> <mm> <aa>   Ajusta la fecha; el dia de la semana se calcula solo
 *   rtcrun <on|off>          Arranca o detiene el oscilador del DS1307 (bit CH)
 *   acc                      Ultima lectura del MPU-6050 (cada 50 ms) en g y en cuentas
 *   capture                  Toma 512 muestras por eje a 1 kHz; al final informa ms y perdidas
 *   dump                     Envia la captura en CSV: n,ax,ay,az (cuentas) y un resumen
 *   color <r> <g> <b>        Los 4 LEDs del mismo color (0..255), solo en modo manual
 *   led <1..4> <r> <g> <b>   Un solo LED (0..255), solo en modo manual
 *   bright <0..100>          Brillo global de la cinta en %
 *   off                      Apaga la cinta, solo en modo manual
 *   modo <manual|nivel>      Manual: la cinta obedece a los comandos. Nivel: la mueve el MPU
 *
 * ===================== INDICE ===================== *
 *
 * Buscar con Ctrl+F el nombre exacto de cada seccion:
 *   INCLUDES Y DEFINES, VARIABLES GLOBALES, PROTOTIPOS, MAIN Y FSM, RELOJ, MCO, TEMPORIZADORES,
 *   UART, COMANDOS, I2C, MPU-6050, DS1307, OLED, CINTA WS2812, CALLBACKS
 *
 ******************************************************************************
 */

/* ########################### INCLUDES Y DEFINES ########################### */

#include <stdint.h>                                     /* Tipos de ancho fijo: uint8_t, int16_t, uint32_t */
#include <stdio.h>                                      /* snprintf para armar los mensajes */
#include <stdlib.h>                                     /* strtol para validar los numeros de los comandos */
#include <string.h>                                     /* memcpy, memset, strcmp y strlen */
#include "stm32f4xx_hal.h"                              /* HAL del STM32F4 (incluye las definiciones CMSIS) */

#define LED_ESTADO_PUERTO GPIOC                         /* LED de la Black Pill en el puerto C */
#define LED_ESTADO_PIN GPIO_PIN_13                      /* PC13, activo en bajo */
#define TIM10_PSC 9999U                                 /* 100 MHz / 10000 = 10 kHz: tick de 100 us */
#define TIM10_ARR 2499U                                 /* 2500 x 100 us = 250 ms */
#define TIM11_PSC 9999U                                 /* 100 MHz / 10000 = 10 kHz: tick de 100 us */
#define TIM11_ARR 499U                                  /* 500 x 100 us = 50 ms */
#define TICKS_POR_REFRESCO 4U                           /* 4 x 50 ms = 200 ms entre refrescos de OLED y RTC */
#define TICKS_POR_REINTENTO 20U                         /* 20 x 50 ms = 1 s entre reintentos de OLED y MPU */
#define ESPERA_MODULOS_MS 100U                          /* Arranque del SSD1306 y del MPU-6050 tras recibir alimentacion */

#define UART_BAUDIOS 115200U                            /* Velocidad de la consola */
#define RX_BLOQUE 32U                                   /* Tamano de cada bloque ping-pong de recepcion */
#define TX_COLA 1024U                                   /* Bytes que caben en la cola de transmision */
#define LINEA_MAX 63U                                   /* Caracteres de un comando, sin contar el '\0' */
#define MAX_PALABRAS 5U                                 /* led <n> <r> <g> <b> es el comando mas largo */
#define DUMP_ESPACIO_MIN 80U                            /* Espacio libre en la cola antes de escribir una linea CSV */

#define I2C_TIMEOUT_MS 10U                              /* Tiempo maximo de una transferencia bloqueante */
#define I2C1_TIMEOUT_DMA_MS 50U                         /* Un cuadro de la OLED tarda ~23 ms: 50 ms ya es una falla */
#define I2C1_PULSOS_CLEAR 9U                            /* 8 bits + ACK: lo maximo que un esclavo puede tener SDA en bajo */
#define I2C1_ESPERA_CLEAR 250U                          /* Vueltas de espera_bus_clear(): mas de 5 us a 100 MHz */

#define MPU_DIRECCION (0x68U << 1)                      /* 0x68 con AD0 a GND, corrida 1 bit para el HAL */
#define MPU_REG_SMPLRT_DIV 0x19U                        /* Register 25: divisor de la tasa de muestreo */
#define MPU_REG_CONFIG 0x1AU                            /* Register 26: filtro pasa bajas (DLPF) */
#define MPU_REG_ACCEL_CONFIG 0x1CU                      /* Register 28: escala del acelerometro */
#define MPU_REG_INT_PIN_CFG 0x37U                       /* Register 55: comportamiento del pin INT */
#define MPU_REG_INT_ENABLE 0x38U                        /* Register 56: fuentes de interrupcion */
#define MPU_REG_ACCEL_XOUT_H 0x3BU                      /* Register 59: primer byte de los datos (X alto) */
#define MPU_REG_PWR_MGMT_1 0x6BU                        /* Register 107: sueno y fuente de reloj */
#define MPU_BYTES_DATOS 6U                              /* X, Y, Z de 16 bits = 6 bytes */
#define MPU_CUENTAS_POR_G 16384                         /* Sensibilidad en +-2 g */
#define MPU_INT_PIN GPIO_PIN_0                          /* PB0 recibe el pin INT del MPU */
#define NUM_MUESTRAS 512U                               /* Muestras por eje en una captura */

#define RTC_DIRECCION (0x68U << 1)                      /* 0x68 del DS1307, corrida 1 bit para el HAL */
#define RTC_REG_SEGUNDOS 0x00U                          /* Primer registro de tiempo (y bit CH) */
#define RTC_REG_DIA_SEMANA 0x03U                        /* Primer registro de la fecha */
#define RTC_BIT_CH 0x80U                                /* Bit 7 de los segundos: 1 = oscilador detenido */

#define OLED_DIRECCION (0x3CU << 1)                     /* 0x3C de la SSD1306, corrida 1 bit para el HAL */
#define OLED_CONTROL_CMD 0x00U                          /* Byte de control: lo que sigue son comandos */
#define OLED_CONTROL_DATOS 0x40U                        /* Byte de control: lo que sigue son pixeles */
#define OLED_ANCHO 128U                                 /* Columnas de la pantalla */
#define OLED_PAGINAS 8U                                 /* 64 filas / 8 pixeles por pagina */
#define OLED_BYTES (OLED_ANCHO * OLED_PAGINAS)          /* 1024 bytes por cuadro */
#define OLED_COLUMNAS_TEXTO 21U                         /* 128 / 6 pixeles por caracter */
#define FUENTE_ANCHO 5U                                 /* Columnas de cada caracter */
#define FUENTE_PASO 6U                                  /* 5 columnas + 1 de espacio */

#define CINTA_NUM_LEDS 4U                               /* LEDs de la cinta */
#define CINTA_BIT_0 0xC0U                               /* 11000000: 320 ns alto, 960 ns bajo */
#define CINTA_BIT_1 0xF8U                               /* 11111000: 800 ns alto, 480 ns bajo */
#define CINTA_CEROS_INICIO 240U                         /* 240 bytes x 1.28 us = ~307 us de reset en bajo antes de los datos */
#define CINTA_CEROS_FIN 240U                            /* 240 x 1.28 us = 307 us de reset al final */
#define CINTA_BYTES_DATOS (CINTA_NUM_LEDS * 24U)        /* 4 LEDs x 24 bits = 96 bytes */
#define CINTA_BUFFER (CINTA_CEROS_INICIO + CINTA_BYTES_DATOS + CINTA_CEROS_FIN) /* 576 bytes */
#define NIVEL_PASO 1638                                 /* 0.1 g en cuentas: zona muerta y paso por LED */
#define NIVEL_SIGNO_X 1                                 /* Cambiar a -1 si derecha e izquierda quedan al reves */
#define NIVEL_SIGNO_Y 1                                 /* Cambiar a -1 si adelante y atras quedan al reves */

typedef enum {                                          /* Estados de la maquina de estados principal */
    ESTADO_INICIO = 0,                                  /* Configuracion de perifericos y saludo */
    ESTADO_IDLE,                                        /* Reposo, revisa banderas */
    ESTADO_PROCESAR_RX,                                 /* Pasa los bytes recibidos a la linea */
    ESTADO_EJECUTAR_COMANDO,                            /* Llego un Enter: ejecuta la linea */
    ESTADO_ENVIAR_UART,                                 /* Arranca la DMA de TX con la cola */
    ESTADO_ENVIAR_DUMP,                                 /* Escribe lineas CSV de la captura */
    ESTADO_TICK,                                        /* Pasaron 50 ms */
    ESTADO_LEER_MPU,                                    /* Lanza la lectura del MPU por DMA */
    ESTADO_GUARDAR_DATO_MPU,                            /* Llegaron los 6 bytes del MPU */
    ESTADO_ACTUALIZAR_NIVEL,                            /* Recalcula la barra del modo nivel */
    ESTADO_INICIAR_CAPTURA,                             /* Habilita EXTI0 para capturar */
    ESTADO_FIN_CAPTURA,                                 /* Se completaron las 512 muestras */
    ESTADO_LEER_RTC,                                    /* Lee fecha y hora del DS1307 */
    ESTADO_REFRESCAR_OLED,                              /* Dibuja y envia un cuadro a la OLED */
    ESTADO_REINTENTAR,                                  /* Repite la inicializacion de la OLED o el MPU */
    ESTADO_ENVIAR_CINTA,                                /* Envia los colores a la cinta por SPI */
    ESTADO_RECUPERAR_I2C1,                              /* I2C1 fallo: bus clear y reconfiguracion */
    ESTADO_ERROR,                                       /* Estado invalido: se recupera hacia IDLE */
    NUM_ESTADOS                                         /* Centinela: cantidad de estados, valida el rango */
} estado_t;                                             /* Tipo de la variable estado */

typedef enum {                                          /* Eventos que llevan a la FSM de IDLE a otro estado */
    EV_NINGUNO = 0,                                     /* No hay banderas levantadas */
    EV_RECUPERAR_I2C1,                                  /* I2C1 fallo o su DMA no termino a tiempo */
    EV_DATO_MPU,                                        /* I2C1: llegaron los 6 bytes del MPU */
    EV_MPU_INT,                                         /* EXTI0: el MPU tiene una muestra nueva */
    EV_UART_RX,                                         /* USART2: hay un bloque recibido */
    EV_TICK,                                            /* TIM11: pasaron 50 ms */
    EV_INICIAR_CAPTURA,                                 /* capture ya puede arrancar */
    EV_LEER_MPU,                                        /* Toca leer el MPU y el bus esta libre */
    EV_LEER_RTC,                                        /* Toca leer el RTC */
    EV_REFRESCAR_OLED,                                  /* Toca redibujar y el bus esta libre */
    EV_REINTENTAR,                                      /* Toca reintentar OLED o MPU y el bus esta libre */
    EV_ENVIAR_CINTA,                                    /* Cambiaron los colores y el SPI esta libre */
    EV_ENVIAR_UART,                                     /* Hay texto en la cola y la DMA de TX esta libre */
    EV_ENVIAR_DUMP                                      /* Hay un dump en curso y espacio en la cola */
} evento_t;                                             /* Tipo de la variable evento */

typedef enum {                                          /* Fuentes que puede mostrar el MCO1 */
    MCO_HSI = 0,                                        /* Oscilador interno de 16 MHz */
    MCO_LSE,                                            /* Cristal de 32.768 kHz */
    MCO_HSE,                                            /* Cristal de 25 MHz */
    MCO_PLL,                                            /* Salida principal del PLL (100 MHz) */
    NUM_FUENTES_MCO                                     /* Centinela: cantidad de fuentes */
} fuente_mco_t;                                         /* Tipo de la variable mco_fuente */

typedef enum {                                          /* Modos de la cinta */
    MODO_MANUAL = 0,                                    /* La cinta obedece a color, led y off */
    MODO_NIVEL                                          /* La cinta muestra la inclinacion del MPU */
} modo_cinta_t;                                         /* Tipo de la variable modo_cinta */

/* ########################### VARIABLES GLOBALES ########################### */

TIM_HandleTypeDef htim10;                               /* Handle de TIM10 (blinky), lo usa stm32f4xx_it.c */
TIM_HandleTypeDef htim11;                               /* Handle de TIM11 (tick de 50 ms) */
UART_HandleTypeDef huart2;                              /* Handle de la USART2 (consola) */
DMA_HandleTypeDef hdma_usart2_rx;                       /* DMA1 Stream5: recepcion de la USART2 */
DMA_HandleTypeDef hdma_usart2_tx;                       /* DMA1 Stream6: transmision de la USART2 */
I2C_HandleTypeDef hi2c1;                                /* Handle de I2C1 (MPU-6050 + OLED) */
I2C_HandleTypeDef hi2c2;                                /* Handle de I2C2 (DS1307) */
DMA_HandleTypeDef hdma_i2c1_rx;                         /* DMA1 Stream0: lecturas de I2C1 */
DMA_HandleTypeDef hdma_i2c1_tx;                         /* DMA1 Stream7: escrituras de I2C1 */
SPI_HandleTypeDef hspi1;                                /* Handle de SPI1 (cinta) */
DMA_HandleTypeDef hdma_spi1_tx;                         /* DMA2 Stream3: transmision de SPI1 */

volatile uint8_t bandera_tick = 0U;                     /* La levanta TIM11 cada 50 ms */
volatile uint8_t bandera_mpu_int = 0U;                  /* La levanta EXTI0 con cada pulso de INT */
volatile uint8_t bandera_mpu_dato = 0U;                 /* La levanta la DMA de I2C1 al traer los 6 bytes */
volatile uint8_t i2c1_ocupado = 0U;                     /* 1 mientras una transferencia de I2C1 por DMA esta en curso */
volatile uint8_t i2c1_falla = 0U;                       /* La levanta el callback de error de I2C1 (o la FSM si el HAL falla) */
volatile uint8_t cinta_ocupada = 0U;                    /* 1 mientras la DMA de SPI1 envia la cinta */
volatile uint8_t tx_ocupado = 0U;                       /* 1 mientras la DMA de TX de la USART2 envia */
volatile uint8_t rx_listo[2] = {0U, 0U};                /* 1 = el bloque ya lo entrego la DMA y es de la FSM */
volatile uint16_t rx_tamano[2] = {0U, 0U};              /* Bytes que trajo cada bloque */
volatile uint8_t rx_indice_dma = 0U;                    /* Bloque que esta llenando la DMA */
volatile uint8_t rx_pausada = 0U;                       /* 1 = los dos bloques estaban ocupados y se dejo de recibir */
volatile uint32_t muestras_perdidas = 0U;               /* Pulsos de INT que llegaron con la bandera aun arriba */
volatile uint32_t recuperaciones_uart = 0U;             /* Veces que un error obligo a rearmar la RX de la USART2 */

estado_t estado = ESTADO_INICIO;                        /* Estado actual de la FSM, arranca en INICIO */
evento_t evento = EV_NINGUNO;                           /* Ultimo evento leido por IDLE */

uint8_t lse_ok = 0U;                                    /* 1 si el cristal LSE arranco */
fuente_mco_t mco_fuente = MCO_PLL;                      /* Fuente actual del MCO1 */
uint8_t mco_divisor = 4U;                               /* Preescaler actual del MCO1 (1 a 5) */
uint8_t cuenta_ticks = 0U;                              /* Ticks de 50 ms desde el ultimo refresco */
uint8_t cuenta_reintento = 0U;                          /* Ticks de 50 ms desde el ultimo reintento */
uint8_t reintento_pendiente = 0U;                       /* TICK pidio reintentar la OLED o el MPU */
uint32_t i2c1_inicio_ms = 0U;                           /* HAL_GetTick() al lanzar la ultima DMA de I2C1 */
uint8_t i2c1_era_oled = 0U;                             /* Quien uso I2C1 por ultima vez: 1 = OLED, 0 = MPU */
uint32_t recuperaciones_i2c1 = 0U;                      /* Bus clear hechos en I2C1 (suma de MPU y OLED) */
uint32_t recuperaciones_mpu = 0U;                       /* De ellos, con una lectura del MPU en curso */
uint32_t recuperaciones_oled = 0U;                      /* De ellos, con un cuadro de la OLED en curso */

uint8_t rx_bloque[2][RX_BLOQUE];                        /* Los dos bloques ping-pong que llena la DMA */
uint8_t rx_lectura = 0U;                                /* Bloque que esta procesando la FSM */
uint16_t rx_posicion = 0U;                              /* Siguiente byte por procesar dentro del bloque */
uint8_t tx_cola[TX_COLA];                               /* Cola donde el programa deja lo que se va a enviar */
uint16_t tx_largo = 0U;                                 /* Bytes que hay en la cola */
uint8_t tx_dma[TX_COLA];                                /* Copia fija que lee la DMA durante el envio */
char linea[LINEA_MAX + 1U];                             /* Comando que se va escribiendo, con espacio para el '\0' */
uint16_t linea_largo = 0U;                              /* Caracteres que lleva la linea */
uint8_t linea_muy_larga = 0U;                           /* 1 si se escribieron mas de LINEA_MAX caracteres */

uint8_t mpu_ok = 0U;                                    /* 1 si el MPU acepto la configuracion */
uint8_t mpu_rx[MPU_BYTES_DATOS];                        /* Bytes que trae la DMA del MPU (big-endian) */
uint8_t mpu_pendiente = 0U;                             /* TICK pidio una lectura del MPU */
int16_t acc_x = 0;                                      /* Ultima aceleracion en X (cuentas) */
int16_t acc_y = 0;                                      /* Ultima aceleracion en Y (cuentas) */
int16_t acc_z = 0;                                      /* Ultima aceleracion en Z (cuentas) */
int16_t captura_x[NUM_MUESTRAS];                        /* Muestras del eje X: 16 bits con signo como el sensor */
int16_t captura_y[NUM_MUESTRAS];                        /* Muestras del eje Y */
int16_t captura_z[NUM_MUESTRAS];                        /* Muestras del eje Z */
uint16_t captura_indice = 0U;                           /* Muestras guardadas en la captura actual */
uint8_t captura_solicitada = 0U;                        /* Llego el comando capture y aun no arranca */
uint8_t captura_anunciada = 0U;                         /* La OLED ya recibio el cuadro con CAPTURANDO */
uint8_t captura_activa = 0U;                            /* EXTI0 habilitada, se estan tomando muestras */
uint8_t hay_captura = 0U;                               /* 1 si ya hay una captura completa para dump */
uint32_t captura_inicio_ms = 0U;                        /* HAL_GetTick() al habilitar EXTI0 */
uint32_t captura_duracion_ms = 0U;                      /* Lo que tardaron las 512 muestras */
uint8_t dump_activo = 0U;                               /* 1 mientras se envia el CSV */
uint16_t dump_indice = 0U;                              /* Siguiente muestra por enviar en el CSV */

uint8_t rtc_ok = 0U;                                    /* 1 si el DS1307 respondio en el ultimo acceso */
uint8_t rtc_pendiente = 0U;                             /* TICK pidio leer el RTC */
uint8_t rtc_detenido = 0U;                              /* Copia del bit CH: 1 = oscilador detenido */
uint8_t rtc_segundo = 0U;                               /* Segundos (0 a 59) */
uint8_t rtc_minuto = 0U;                                /* Minutos (0 a 59) */
uint8_t rtc_hora = 0U;                                  /* Horas (0 a 23) */
uint8_t rtc_dia_semana = 0U;                            /* 1 = lunes ... 7 = domingo */
uint8_t rtc_dia = 0U;                                   /* Dia del mes (1 a 31) */
uint8_t rtc_mes = 0U;                                   /* Mes (1 a 12) */
uint8_t rtc_anio = 0U;                                  /* Ano de 2000 a 2099, se guarda 00 a 99 */

uint8_t oled_ok = 0U;                                   /* 1 si la OLED acepto los comandos de arranque */
uint8_t oled_pendiente = 0U;                            /* Alguien pidio redibujar la pantalla */
uint8_t oled_buffer[OLED_BYTES];                        /* Framebuffer: 8 paginas de 128 columnas */

modo_cinta_t modo_cinta = MODO_MANUAL;                  /* La cinta arranca en modo manual */
uint8_t cinta_rgb[CINTA_NUM_LEDS][3];                   /* Rojo, verde y azul de cada LED (0 a 255) */
uint8_t color_actual[3] = {0U, 0U, 0U};                 /* Ultimo color general (lo muestra la OLED) */
uint8_t brillo = 50U;                                   /* Brillo global en %: la mitad para no exigir tanto al USB */
uint8_t cinta_pendiente = 0U;                           /* Cambiaron los colores y hay que enviarlos */
uint8_t cinta_buffer[CINTA_BUFFER];                     /* Bytes SPI: ceros, 96 bytes de datos y ceros */

/* ############################### PROTOTIPOS ############################### */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim); /* Fin de periodo de TIM10 y TIM11 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);         /* Pulso de INT del MPU */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c); /* Fin de la lectura del MPU */
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c); /* Fin del cuadro de la OLED */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c);    /* Error en I2C1 */
void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi);   /* Fin del envio a la cinta */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size); /* Bloque recibido */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart); /* Fin de un envio por la USART2 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart); /* Error en la USART2 */
static evento_t get_next_event(void);                   /* Convierte las banderas en un evento */
static void error_fatal(void);                          /* Detiene todo si falla una configuracion basica */
static void config_reloj(void);                         /* HSE + PLL a 100 MHz */
static void config_lse(void);                           /* Enciende el cristal de 32.768 kHz */
static void config_mco(void);                           /* MCO1 en PA8 */
static void mco_aplicar(void);                          /* Escribe fuente y preescaler del MCO1 */
static uint32_t mco_frecuencia(void);                   /* Frecuencia esperada en PA8 */
static void config_led_estado(void);                    /* PC13 como salida */
static void config_tim10(void);                         /* Blinky de 250 ms */
static void config_tim11(void);                         /* Tick de 50 ms */
static void config_uart(void);                          /* USART2 con DMA en RX y TX */
static void uart_iniciar_rx(void);                      /* Arma la DMA de RX en el bloque que toca */
static void uart_bloque_recibido(uint16_t tamano);      /* Cambia de bloque al recibir */
static void uart_liberar_bloque(void);                  /* Devuelve el bloque procesado */
static void uart_enviar(const char *texto);             /* Agrega texto a la cola */
static void uart_enviar_bytes(const uint8_t *datos, uint16_t largo); /* Agrega bytes a la cola */
static uint16_t uart_espacio_libre(void);               /* Bytes libres en la cola */
static void uart_vaciar_cola(void);                     /* Arranca la DMA con lo que hay en la cola */
static uint8_t linea_agregar_byte(uint8_t byte);        /* Arma la linea, 1 si llego Enter */
static void linea_ejecutar(void);                       /* Parte la linea y ejecuta el comando */
static void ejecutar_comando(uint8_t argc, char *argv[]); /* Busca el comando por nombre */
static uint8_t leer_numero(const char *texto, int32_t minimo, int32_t maximo, int32_t *valor); /* strtol con rango */
static void cmd_help(uint8_t argc, char *argv[]);       /* Comando help */
static void cmd_info(uint8_t argc, char *argv[]);       /* Comando info */
static void cmd_mco(uint8_t argc, char *argv[]);        /* Comando mco */
static void cmd_mcodiv(uint8_t argc, char *argv[]);     /* Comando mcodiv */
static void cmd_rtc(uint8_t argc, char *argv[]);        /* Comando rtc */
static void cmd_settime(uint8_t argc, char *argv[]);    /* Comando settime */
static void cmd_setdate(uint8_t argc, char *argv[]);    /* Comando setdate */
static void cmd_rtcrun(uint8_t argc, char *argv[]);     /* Comando rtcrun */
static void cmd_acc(uint8_t argc, char *argv[]);        /* Comando acc */
static void cmd_capture(uint8_t argc, char *argv[]);    /* Comando capture */
static void cmd_dump(uint8_t argc, char *argv[]);       /* Comando dump */
static void cmd_color(uint8_t argc, char *argv[]);      /* Comando color */
static void cmd_led(uint8_t argc, char *argv[]);        /* Comando led */
static void cmd_bright(uint8_t argc, char *argv[]);     /* Comando bright */
static void cmd_off(uint8_t argc, char *argv[]);        /* Comando off */
static void cmd_modo(uint8_t argc, char *argv[]);       /* Comando modo */
static void config_i2c1(void);                          /* I2C1 a 400 kHz con DMA */
static void i2c1_recuperar(void);                       /* Aborta, bus clear y reconfigura I2C1 */
static void i2c1_bus_clear(void);                       /* 9 pulsos en SCL y un STOP por GPIO */
static void espera_bus_clear(void);                     /* Medio periodo de SCL durante el bus clear */
static void config_i2c2(void);                          /* I2C2 a 100 kHz, bloqueante */
static void config_mpu(void);                           /* Registros del MPU y pin INT */
static void mpu_leer_dma(void);                         /* Lanza la lectura de 6 bytes */
static void mpu_guardar_dato(void);                     /* Arma X, Y, Z y los guarda */
static void formatear_g(char *destino, size_t tamano, int16_t cuentas); /* Cuentas a texto en g */
static void captura_iniciar(void);                      /* Habilita EXTI0 */
static void captura_terminar(void);                     /* Deshabilita EXTI0 e informa */
static void dump_enviar_lineas(void);                   /* Escribe lineas CSV en la cola */
static void rtc_leer(void);                             /* Lee los 7 registros del DS1307 */
static uint8_t rtc_escribir(uint8_t registro, uint8_t *datos, uint16_t cantidad); /* Escribe registros */
static uint8_t bcd_a_binario(uint8_t bcd);              /* 0x59 -> 59 */
static uint8_t binario_a_bcd(uint8_t valor);            /* 59 -> 0x59 */
static uint8_t dias_del_mes(uint8_t mes, uint8_t anio); /* 28 a 31 */
static uint8_t calcular_dia_semana(uint8_t dia, uint8_t mes, uint8_t anio); /* 1 = lunes */
static void config_oled(void);                          /* Comandos de arranque de la SSD1306 */
static void oled_escribir_linea(uint8_t linea_oled, const char *texto); /* Texto al framebuffer */
static void oled_dibujar_pantalla(void);                /* Arma la pantalla completa */
static void oled_enviar_cuadro(void);                   /* Envia el framebuffer por DMA */
static void config_cinta(void);                         /* SPI1 + DMA2 en PB5 */
static void cinta_llenar(uint8_t rojo, uint8_t verde, uint8_t azul); /* Todos los LEDs de un color */
static void cinta_codificar(void);                      /* Colores a bytes SPI */
static void cinta_enviar(void);                         /* Lanza la DMA de SPI1 */
static void nivel_actualizar(void);                     /* Barra segun la inclinacion */

/* ############################### MAIN Y FSM ############################### */

int main(void)                                          /* Programa principal */
{
    while (1) {                                         /* Ciclo infinito de la FSM, nunca se bloquea */
        if (estado >= NUM_ESTADOS) {                    /* Estado fuera de rango (RAM corrupta)? */
            estado = ESTADO_ERROR;                      /* Se recupera por ESTADO_ERROR */
        }                                               /* Fin de la validacion */

        switch (estado) {                               /* Ejecuta el estado actual */
        case ESTADO_INICIO:                             /* Estado de arranque */
            HAL_Init();                                 /* SysTick de 1 ms y agrupacion de prioridades del NVIC */
            config_reloj();                             /* 100 MHz desde el HSE */
            config_led_estado();                        /* PC13 como salida */
            config_tim10();                             /* El LED parpadea desde aqui, aun si lo demas falla */
            config_lse();                               /* Puede tardar hasta 5 s si el cristal no arranca */
            config_mco();                               /* PA8 con PLL / 4 */
            config_uart();                              /* Consola en PA2/PA3 */
            config_i2c1();                              /* Bus del MPU y la OLED */
            config_i2c2();                              /* Bus del RTC */
            HAL_Delay(ESPERA_MODULOS_MS);               /* La OLED y el MPU necesitan 100 ms tras recibir alimentacion */
            config_mpu();                               /* Registros del MPU y pin INT */
            config_oled();                              /* Arranque de la SSD1306 */
            rtc_leer();                                 /* Primera lectura: dice si el RTC responde */
            config_cinta();                             /* SPI1 y su DMA */
            uart_iniciar_rx();                          /* La recepcion arranca en el bloque 0 */
            uart_enviar("\r\nParcial Taller V - Black Pill a 100 MHz\r\n"); /* Saludo */
            uart_enviar(oled_ok ? "OLED: ok | " : "OLED: falla | "); /* Estado de la OLED */
            uart_enviar(mpu_ok ? "MPU-6050: ok | " : "MPU-6050: falla | "); /* Estado del MPU */
            uart_enviar(rtc_ok ? "RTC: ok | " : "RTC: falla | "); /* Estado del DS1307 */
            uart_enviar(lse_ok ? "LSE: ok\r\n" : "LSE: falla\r\n"); /* Estado del cristal LSE */
            uart_enviar("Escriba help para ver los comandos\r\n> "); /* Invitacion a escribir */
            cinta_pendiente = 1U;                       /* Primer envio: la cinta arranca apagada */
            oled_pendiente = 1U;                        /* Primer cuadro de la OLED */
            config_tim11();                             /* El tick arranca cuando todo esta listo */
            estado = ESTADO_IDLE;                       /* Pasa a reposo */
            break;                                      /* Fin de INICIO */

        case ESTADO_IDLE:                               /* Estado de reposo, unico que lee eventos */
            evento = get_next_event();                  /* Toma un evento (y baja su bandera) */
            switch (evento) {                           /* Transiciones segun el evento */
            case EV_RECUPERAR_I2C1:                     /* I2C1 fallo o se quedo trabado */
                estado = ESTADO_RECUPERAR_I2C1;         /* Va a recuperar el bus */
                break;                                  /* Fin de EV_RECUPERAR_I2C1 */

            case EV_DATO_MPU:                           /* Llegaron los 6 bytes del MPU */
                estado = ESTADO_GUARDAR_DATO_MPU;       /* Va a guardarlos */
                break;                                  /* Fin de EV_DATO_MPU */

            case EV_MPU_INT:                            /* Muestra nueva durante la captura */
                estado = ESTADO_LEER_MPU;               /* Va a leerla */
                break;                                  /* Fin de EV_MPU_INT */

            case EV_UART_RX:                            /* Hay un bloque recibido */
                estado = ESTADO_PROCESAR_RX;            /* Va a procesar sus bytes */
                break;                                  /* Fin de EV_UART_RX */

            case EV_TICK:                               /* Pasaron 50 ms */
                estado = ESTADO_TICK;                   /* Va a repartir las tareas periodicas */
                break;                                  /* Fin de EV_TICK */

            case EV_INICIAR_CAPTURA:                    /* La captura ya puede arrancar */
                estado = ESTADO_INICIAR_CAPTURA;        /* Va a habilitar EXTI0 */
                break;                                  /* Fin de EV_INICIAR_CAPTURA */

            case EV_LEER_MPU:                           /* Lectura periodica del MPU */
                estado = ESTADO_LEER_MPU;               /* Va a lanzarla */
                break;                                  /* Fin de EV_LEER_MPU */

            case EV_LEER_RTC:                           /* Lectura periodica del RTC */
                estado = ESTADO_LEER_RTC;               /* Va a leerlo */
                break;                                  /* Fin de EV_LEER_RTC */

            case EV_REINTENTAR:                         /* La OLED o el MPU no han respondido */
                estado = ESTADO_REINTENTAR;             /* Va a reintentar su inicializacion */
                break;                                  /* Fin de EV_REINTENTAR */

            case EV_REFRESCAR_OLED:                     /* Toca redibujar la pantalla */
                estado = ESTADO_REFRESCAR_OLED;         /* Va a dibujar y enviar */
                break;                                  /* Fin de EV_REFRESCAR_OLED */

            case EV_ENVIAR_CINTA:                       /* Colores nuevos para la cinta */
                estado = ESTADO_ENVIAR_CINTA;           /* Va a enviarlos */
                break;                                  /* Fin de EV_ENVIAR_CINTA */

            case EV_ENVIAR_UART:                        /* Hay texto por enviar */
                estado = ESTADO_ENVIAR_UART;            /* Va a arrancar la DMA de TX */
                break;                                  /* Fin de EV_ENVIAR_UART */

            case EV_ENVIAR_DUMP:                        /* El CSV sigue en curso */
                estado = ESTADO_ENVIAR_DUMP;            /* Va a escribir mas lineas */
                break;                                  /* Fin de EV_ENVIAR_DUMP */

            case EV_NINGUNO:                            /* No hay eventos */
            default:                                    /* Evento desconocido */
                estado = ESTADO_IDLE;                   /* Se queda en reposo */
                break;                                  /* Fin de EV_NINGUNO */
            }                                           /* Fin del switch de eventos */
            break;                                      /* Fin de IDLE */

        case ESTADO_PROCESAR_RX:                        /* Bytes recibidos por la USART2 */
            estado = ESTADO_IDLE;                       /* Si no llega un Enter vuelve a reposo */
            while (rx_posicion < rx_tamano[rx_lectura]) { /* Recorre lo que falta del bloque */
                rx_posicion++;                          /* Avanza antes, asi el Enter no se repite al volver */
                if (linea_agregar_byte(rx_bloque[rx_lectura][rx_posicion - 1U]) != 0U) { /* Fue Enter? */
                    estado = ESTADO_EJECUTAR_COMANDO;   /* La linea esta completa */
                    break;                              /* El resto del bloque se procesa despues del comando */
                }                                       /* Fin de la revision del Enter */
            }                                           /* Fin del recorrido */
            if (estado == ESTADO_IDLE) {                /* Se proceso el bloque completo? */
                uart_liberar_bloque();                  /* Se devuelve para que la DMA lo pueda usar */
            }                                           /* Fin de la liberacion */
            break;                                      /* Fin de PROCESAR_RX */

        case ESTADO_EJECUTAR_COMANDO:                   /* Llego un Enter */
            linea_ejecutar();                           /* Ejecuta y deja la linea vacia */
            estado = ESTADO_IDLE;                       /* Si quedan bytes, EV_UART_RX vuelve a PROCESAR_RX */
            break;                                      /* Fin de EJECUTAR_COMANDO */

        case ESTADO_ENVIAR_UART:                        /* Hay texto en la cola */
            uart_vaciar_cola();                         /* Copia y arranca la DMA de TX */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo mientras se envia */
            break;                                      /* Fin de ENVIAR_UART */

        case ESTADO_ENVIAR_DUMP:                        /* CSV en curso */
            dump_enviar_lineas();                       /* Escribe las lineas que quepan */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo */
            break;                                      /* Fin de ENVIAR_DUMP */

        case ESTADO_TICK:                               /* Pasaron 50 ms */
            mpu_pendiente = mpu_ok;                     /* Pide una lectura del MPU si esta vivo */
            cuenta_ticks++;                             /* Cuenta los ticks hasta el refresco */
            if (cuenta_ticks >= TICKS_POR_REFRESCO) {   /* Ya pasaron 200 ms? */
                cuenta_ticks = 0U;                      /* Empieza otra ventana de 200 ms */
                rtc_pendiente = 1U;                     /* Pide leer el RTC (y despues la OLED) */
            }                                           /* Fin del conteo */
            cuenta_reintento++;                         /* Cuenta los ticks hasta el reintento */
            if (cuenta_reintento >= TICKS_POR_REINTENTO) { /* Ya paso 1 s? */
                cuenta_reintento = 0U;                  /* Empieza otro segundo */
                reintento_pendiente = ((oled_ok == 0U) || (mpu_ok == 0U)) ? 1U : 0U; /* Solo si alguno fallo */
            }                                           /* Fin del conteo del reintento */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo */
            break;                                      /* Fin de TICK */

        case ESTADO_LEER_MPU:                           /* Toca leer el MPU */
            mpu_leer_dma();                             /* Lanza los 6 bytes por DMA */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo mientras llegan */
            break;                                      /* Fin de LEER_MPU */

        case ESTADO_GUARDAR_DATO_MPU:                   /* Llegaron los 6 bytes */
            mpu_guardar_dato();                         /* Arma X, Y, Z (y los guarda si hay captura) */
            if (captura_activa != 0U) {                 /* Se esta capturando? */
                if (captura_indice >= NUM_MUESTRAS) {   /* Ya estan las 512? */
                    estado = ESTADO_FIN_CAPTURA;        /* Va a cerrar la captura */
                } else {                                /* Faltan muestras */
                    estado = ESTADO_IDLE;               /* Espera el siguiente pulso de INT */
                }                                       /* Fin de la revision de la captura */
            } else if (modo_cinta == MODO_NIVEL) {      /* Sin captura y la cinta en nivel? */
                estado = ESTADO_ACTUALIZAR_NIVEL;       /* Va a mover la barra */
            } else {                                    /* Modo manual */
                estado = ESTADO_IDLE;                   /* El dato solo queda para acc y la OLED */
            }                                           /* Fin de las transiciones */
            break;                                      /* Fin de GUARDAR_DATO_MPU */

        case ESTADO_ACTUALIZAR_NIVEL:                   /* Modo nivel */
            nivel_actualizar();                         /* Calcula la barra y pide enviarla */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo */
            break;                                      /* Fin de ACTUALIZAR_NIVEL */

        case ESTADO_INICIAR_CAPTURA:                    /* La captura puede arrancar */
            captura_iniciar();                          /* Reinicia contadores y habilita EXTI0 */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo: los pulsos traen las muestras */
            break;                                      /* Fin de INICIAR_CAPTURA */

        case ESTADO_FIN_CAPTURA:                        /* Se completaron las 512 muestras */
            captura_terminar();                         /* Deshabilita EXTI0 e informa */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo */
            break;                                      /* Fin de FIN_CAPTURA */

        case ESTADO_LEER_RTC:                           /* Toca leer el RTC */
            rtc_leer();                                 /* Lee los 7 registros por I2C2 */
            oled_pendiente = 1U;                        /* Con la hora nueva se redibuja la pantalla */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo */
            break;                                      /* Fin de LEER_RTC */

        case ESTADO_REFRESCAR_OLED:                     /* Toca redibujar */
            if (oled_ok != 0U) {                        /* La OLED respondio (al arrancar o en un reintento)? */
                oled_dibujar_pantalla();                /* Arma el framebuffer */
                oled_enviar_cuadro();                   /* Lo envia por DMA */
            }                                           /* Fin del refresco */
            captura_anunciada = captura_solicitada;     /* Si habia capture, ya se mostro */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo mientras se envia */
            break;                                      /* Fin de REFRESCAR_OLED */

        case ESTADO_REINTENTAR:                         /* La OLED o el MPU fallaron */
            if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET) { /* Un modulo sin alimentacion dejo SDA o SCL en bajo? */
                i2c1_falla = 1U;                        /* Primero la recuperacion de I2C1 (bus clear); se reintenta en 1 s */
            } else {                                    /* El bus esta libre */
                if (oled_ok == 0U) {                    /* La OLED sigue en falla? */
                    config_oled();                      /* Secuencia de arranque completa (~1 ms, bloqueante) */
                    oled_pendiente = oled_ok;           /* Si ya responde se dibuja enseguida */
                }                                       /* Fin de la OLED */
                if (mpu_ok == 0U) {                     /* El MPU sigue en falla? */
                    config_mpu();                       /* Los 6 registros y el pin INT otra vez (~1 ms, bloqueante) */
                }                                       /* Fin del MPU: con mpu_ok = 1 el siguiente tick ya lo lee */
            }                                           /* Fin del reintento */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo */
            break;                                      /* Fin de REINTENTAR */

        case ESTADO_ENVIAR_CINTA:                       /* Colores nuevos */
            cinta_enviar();                             /* Codifica y lanza la DMA de SPI1 */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo mientras se envia */
            break;                                      /* Fin de ENVIAR_CINTA */

        case ESTADO_RECUPERAR_I2C1:                     /* I2C1 fallo */
            i2c1_recuperar();                           /* Bus clear, reconfiguracion y aviso */
            estado = ESTADO_IDLE;                       /* El siguiente tick y refresco siguen normal */
            break;                                      /* Fin de RECUPERAR_I2C1 */

        case ESTADO_ERROR:                              /* Recuperacion de un estado invalido */
        default:                                        /* Cualquier estado desconocido */
            estado = ESTADO_IDLE;                       /* Vuelve a reposo de forma segura */
            break;                                      /* Fin de ERROR */
        }                                               /* Fin del switch de estado */
    }                                                   /* Fin del while */
}                                                       /* Fin de main */

static evento_t get_next_event(void)                    /* Convierte las banderas en UN evento */
{
    if ((i2c1_falla != 0U) || ((i2c1_ocupado != 0U) && ((HAL_GetTick() - i2c1_inicio_ms) > I2C1_TIMEOUT_DMA_MS))) { /* Prioridad 0: I2C1 fallo o su DMA se trabo */
        i2c1_falla = 0U;                                /* Se atiende una sola vez */
        return EV_RECUPERAR_I2C1;                       /* Evento de recuperacion */
    }                                                   /* Fin de la falla de I2C1 */
    if (bandera_mpu_dato) {                             /* Prioridad 1: guardar el dato antes de pedir otro */
        bandera_mpu_dato = 0U;                          /* Se atiende una sola vez */
        return EV_DATO_MPU;                             /* Evento del dato del MPU */
    }                                                   /* Fin del dato del MPU */
    if ((bandera_mpu_int != 0U) && (i2c1_ocupado == 0U)) { /* Prioridad 2: muestra nueva con el bus libre */
        bandera_mpu_int = 0U;                           /* Se atiende una sola vez */
        return EV_MPU_INT;                              /* Evento del pin INT */
    }                                                   /* Fin del pin INT */
    if (rx_listo[rx_lectura] != 0U) {                   /* Prioridad 3: bloque recibido */
        return EV_UART_RX;                              /* La bandera la baja uart_liberar_bloque() */
    }                                                   /* Fin de la recepcion */
    if (bandera_tick) {                                 /* Prioridad 4: tick de 50 ms */
        bandera_tick = 0U;                              /* Se atiende una sola vez */
        return EV_TICK;                                 /* Evento del tick */
    }                                                   /* Fin del tick */
    if ((captura_solicitada != 0U) && (captura_anunciada != 0U) && (i2c1_ocupado == 0U)) { /* Prioridad 5 */
        return EV_INICIAR_CAPTURA;                      /* captura_iniciar() baja las banderas */
    }                                                   /* Fin del inicio de captura */
    if ((mpu_pendiente != 0U) && (i2c1_ocupado == 0U) && (captura_activa == 0U)) { /* Prioridad 6 */
        mpu_pendiente = 0U;                             /* Se atiende una sola vez */
        return EV_LEER_MPU;                             /* Evento de lectura periodica */
    }                                                   /* Fin de la lectura periodica */
    if ((rtc_pendiente != 0U) && (captura_activa == 0U)) { /* Prioridad 7: RTC, nunca durante la captura */
        rtc_pendiente = 0U;                             /* Se atiende una sola vez */
        return EV_LEER_RTC;                             /* Evento del RTC */
    }                                                   /* Fin del RTC */
    if ((oled_pendiente != 0U) && (i2c1_ocupado == 0U) && (captura_activa == 0U)) { /* Prioridad 8 */
        oled_pendiente = 0U;                            /* Se atiende una sola vez */
        return EV_REFRESCAR_OLED;                       /* Evento de la OLED */
    }                                                   /* Fin de la OLED */
    if ((reintento_pendiente != 0U) && (i2c1_ocupado == 0U) && (captura_activa == 0U)) { /* Prioridad 8b: reintento */
        reintento_pendiente = 0U;                       /* Se atiende una sola vez */
        return EV_REINTENTAR;                           /* Evento del reintento */
    }                                                   /* Fin del reintento */
    if ((cinta_pendiente != 0U) && (cinta_ocupada == 0U)) { /* Prioridad 9: cinta con el SPI libre */
        cinta_pendiente = 0U;                           /* Se atiende una sola vez */
        return EV_ENVIAR_CINTA;                         /* Evento de la cinta */
    }                                                   /* Fin de la cinta */
    if ((tx_largo > 0U) && (tx_ocupado == 0U)) {        /* Prioridad 10: texto con la DMA de TX libre */
        return EV_ENVIAR_UART;                          /* uart_vaciar_cola() vacia la cola */
    }                                                   /* Fin de la transmision */
    if ((dump_activo != 0U) && (uart_espacio_libre() >= DUMP_ESPACIO_MIN)) { /* Prioridad 11: dump */
        return EV_ENVIAR_DUMP;                          /* dump_enviar_lineas() baja dump_activo al final */
    }                                                   /* Fin del dump */
    return EV_NINGUNO;                                  /* No hay nada pendiente */
}                                                       /* Fin de get_next_event */

static void error_fatal(void)                           /* Falla una configuracion sin la cual nada sirve */
{
    __disable_irq();                                    /* Sin interrupciones el LED deja de parpadear: se ve la falla */
    while (1) {                                         /* Se queda aqui; con el depurador se ve en la pila quien llamo */
    }                                                   /* Fin del bloqueo */
}                                                       /* Fin de error_fatal */

/* ################################# RELOJ ################################## */

/*
 * config_reloj: RCC y PWR. Lleva el SYSCLK a 100 MHz con el cristal HSE de 25 MHz y el PLL.
 * Se consulta en el RM0383: seccion 6.3.2 (RCC_PLLCFGR: PLLM, PLLN, PLLP, PLLQ), 6.3.3
 * (RCC_CFGR: SW, HPRE, PPRE1, PPRE2), 5.4.1 (PWR_CR: VOS = escala 1) y 3.4 (FLASH_ACR: LATENCY,
 * 3 estados de espera entre 90 y 100 MHz con VDD de 2.7 a 3.6 V).
 */
static void config_reloj(void)                          /* Configura el reloj del sistema */
{
    RCC_OscInitTypeDef osc = {0};                       /* Configuracion de osciladores y PLL */
    RCC_ClkInitTypeDef clk = {0};                       /* Configuracion de los divisores de bus */

    __HAL_RCC_PWR_CLK_ENABLE();                         /* Reloj del PWR para escribir PWR_CR */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1); /* VOS = escala 1: necesaria para 100 MHz */

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_HSI; /* Se configuran el HSE y el HSI */
    osc.HSEState = RCC_HSE_ON;                          /* HSEON: enciende el cristal de 25 MHz */
    osc.HSIState = RCC_HSI_ON;                          /* HSION: el HSI queda encendido para el MCO1 */
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT; /* Calibracion de fabrica */
    osc.PLL.PLLState = RCC_PLL_ON;                      /* PLLON */
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;              /* PLLSRC = HSE */
    osc.PLL.PLLM = 25U;                                 /* 25 MHz / 25 = 1 MHz a la entrada del VCO */
    osc.PLL.PLLN = 200U;                                /* 1 MHz x 200 = 200 MHz en el VCO */
    osc.PLL.PLLP = RCC_PLLP_DIV2;                       /* 200 MHz / 2 = 100 MHz para el SYSCLK */
    osc.PLL.PLLQ = 4U;                                  /* 200 MHz / 4 = 50 MHz (USB/SDIO, no se usa) */
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {            /* Arranco el HSE y engancho el PLL? */
        error_fatal();                                  /* Sin reloj nada de lo demas funciona */
    }                                                   /* Fin de la revision */

    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2; /* Todos los buses */
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;         /* SW = PLL */
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;                /* HPRE /1: HCLK = 100 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV2;                 /* PPRE1 /2: PCLK1 = 50 MHz (maximo de APB1) */
    clk.APB2CLKDivider = RCC_HCLK_DIV1;                 /* PPRE2 /1: PCLK2 = 100 MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_3) != HAL_OK) { /* 3 estados de espera en la Flash */
        error_fatal();                                  /* Sin reloj nada de lo demas funciona */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de config_reloj */

/*
 * config_lse: RCC_BDCR (RM0383 seccion 6.3.17). Enciende el cristal LSE de 32.768 kHz en una
 * llamada aparte, para que si no arranca el resto del sistema siga sin el. El HAL habilita
 * el acceso al dominio de respaldo (bit DBP de PWR_CR) antes de escribir LSEON.
 */
static void config_lse(void)                            /* Enciende el LSE */
{
    RCC_OscInitTypeDef osc = {0};                       /* Configuracion solo del LSE */

    osc.OscillatorType = RCC_OSCILLATORTYPE_LSE;        /* Solo se toca el LSE */
    osc.LSEState = RCC_LSE_ON;                          /* LSEON */
    osc.PLL.PLLState = RCC_PLL_NONE;                    /* El PLL no se toca */
    lse_ok = (HAL_RCC_OscConfig(&osc) == HAL_OK) ? 1U : 0U; /* Espera LSERDY hasta 5 s */
}                                                       /* Fin de config_lse */

/* ################################## MCO ################################### */

static const char *const mco_nombres[NUM_FUENTES_MCO] = {"hsi", "lse", "hse", "pll"}; /* Nombres para los comandos */
static const uint32_t mco_fuentes[NUM_FUENTES_MCO] = {  /* Valor de MCO1[1:0] de cada fuente */
    RCC_MCO1SOURCE_HSI,                                 /* 00 */
    RCC_MCO1SOURCE_LSE,                                 /* 01 */
    RCC_MCO1SOURCE_HSE,                                 /* 10 */
    RCC_MCO1SOURCE_PLLCLK                               /* 11 */
};                                                      /* Fin de la tabla de fuentes */
static const uint32_t mco_divisores[5] = {              /* Valor de MCO1PRE[2:0] para /1 a /5 */
    RCC_MCODIV_1,                                       /* 0xx: sin division */
    RCC_MCODIV_2,                                       /* 100: /2 */
    RCC_MCODIV_3,                                       /* 101: /3 */
    RCC_MCODIV_4,                                       /* 110: /4 */
    RCC_MCODIV_5                                        /* 111: /5 */
};                                                      /* Fin de la tabla de divisores */

/*
 * config_mco: MCO1 en PA8 (AF0, tabla 9 del datasheet). La fuente va en los bits MCO1[22:21] y
 * el preescaler en MCO1PRE[26:24] de RCC_CFGR (RM0383 seccion 6.3.3). Queda siempre activo.
 */
static void config_mco(void)                            /* Arranca el MCO1 */
{
    mco_fuente = MCO_PLL;                               /* Arranca mostrando el PLL */
    mco_divisor = 4U;                                   /* 100 MHz / 4 = 25 MHz, medible en el osciloscopio */
    mco_aplicar();                                      /* Escribe la configuracion */
}                                                       /* Fin de config_mco */

static void mco_aplicar(void)                           /* Escribe fuente y preescaler en RCC_CFGR */
{
    HAL_RCC_MCOConfig(RCC_MCO1, mco_fuentes[mco_fuente], mco_divisores[mco_divisor - 1U]); /* Tambien deja PA8 en AF0 a muy alta velocidad */
}                                                       /* Fin de mco_aplicar */

static uint32_t mco_frecuencia(void)                    /* Frecuencia que se deberia medir en PA8 */
{
    uint32_t base = 0U;                                 /* Frecuencia de la fuente antes del preescaler */

    switch (mco_fuente) {                               /* Segun la fuente */
    case MCO_HSI:                                       /* Oscilador interno */
        base = HSI_VALUE;                               /* 16 MHz */
        break;                                          /* Fin de HSI */

    case MCO_LSE:                                       /* Cristal de baja velocidad */
        base = LSE_VALUE;                               /* 32 768 Hz */
        break;                                          /* Fin de LSE */

    case MCO_HSE:                                       /* Cristal de alta velocidad */
        base = HSE_VALUE;                               /* 25 MHz */
        break;                                          /* Fin de HSE */

    case MCO_PLL:                                       /* Salida del PLL */
    default:                                            /* Fuente invalida */
        base = HAL_RCC_GetSysClockFreq();               /* 100 MHz, el SYSCLK sale del PLL */
        break;                                          /* Fin de PLL */
    }                                                   /* Fin del switch */
    return base / mco_divisor;                          /* Lo que sale despues del preescaler */
}                                                       /* Fin de mco_frecuencia */

/* ############################# TEMPORIZADORES ############################# */

/*
 * config_led_estado: GPIOC (RM0383 seccion 7.4: MODER, OTYPER, OSPEEDR, PUPDR, BSRR).
 * PC13 como salida push-pull; el LED de la Black Pill es activo en bajo.
 */
static void config_led_estado(void)                     /* Configura el LED de estado */
{
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion del pin */

    __HAL_RCC_GPIOC_CLK_ENABLE();                       /* Reloj del puerto C (RCC_AHB1ENR) */
    HAL_GPIO_WritePin(LED_ESTADO_PUERTO, LED_ESTADO_PIN, GPIO_PIN_SET); /* En alto: LED apagado al arrancar */
    gpio.Pin = LED_ESTADO_PIN;                          /* PC13 */
    gpio.Mode = GPIO_MODE_OUTPUT_PP;                    /* MODER = 01, OTYPER = 0 */
    gpio.Pull = GPIO_NOPULL;                            /* PUPDR = 00 */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;                   /* OSPEEDR = 00: basta para un LED */
    HAL_GPIO_Init(LED_ESTADO_PUERTO, &gpio);            /* Escribe los registros */
}                                                       /* Fin de config_led_estado */

/*
 * config_tim10: Timer_A. TIM10 en modo basico con interrupcion de actualizacion (RM0383
 * seccion 14: TIMx_PSC, TIMx_ARR, TIMx_DIER.UIE). Esta en APB2: cuenta a 100 MHz.
 */
static void config_tim10(void)                          /* Configura el blinky */
{
    __HAL_RCC_TIM10_CLK_ENABLE();                       /* Reloj de TIM10 (RCC_APB2ENR) */
    htim10.Instance = TIM10;                            /* Periferico */
    htim10.Init.Prescaler = TIM10_PSC;                  /* 100 MHz / 10000 = 10 kHz */
    htim10.Init.CounterMode = TIM_COUNTERMODE_UP;       /* Cuenta hacia arriba */
    htim10.Init.Period = TIM10_ARR;                     /* 2500 ticks = 250 ms */
    htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; /* CKD = 00 */
    htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE; /* ARPE = 0: el ARR no cambia */
    if (HAL_TIM_Base_Init(&htim10) != HAL_OK) {         /* Escribe PSC y ARR */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 3U, 0U);   /* Prioridad baja: un LED puede esperar */
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);             /* Habilita TIM10 en el NVIC */
    if (HAL_TIM_Base_Start_IT(&htim10) != HAL_OK) {     /* UIE = 1 y CEN = 1 */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de config_tim10 */

/*
 * config_tim11: Timer_B. TIM11 en modo basico con interrupcion de actualizacion (RM0383
 * seccion 14). Esta en APB2: cuenta a 100 MHz. Marca el ritmo de las tareas periodicas.
 */
static void config_tim11(void)                          /* Configura el tick de 50 ms */
{
    __HAL_RCC_TIM11_CLK_ENABLE();                       /* Reloj de TIM11 (RCC_APB2ENR) */
    htim11.Instance = TIM11;                            /* Periferico */
    htim11.Init.Prescaler = TIM11_PSC;                  /* 100 MHz / 10000 = 10 kHz */
    htim11.Init.CounterMode = TIM_COUNTERMODE_UP;       /* Cuenta hacia arriba */
    htim11.Init.Period = TIM11_ARR;                     /* 500 ticks = 50 ms */
    htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1; /* CKD = 00 */
    htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE; /* ARPE = 0 */
    if (HAL_TIM_Base_Init(&htim11) != HAL_OK) {         /* Escribe PSC y ARR */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
    HAL_NVIC_SetPriority(TIM1_TRG_COM_TIM11_IRQn, 3U, 0U); /* Prioridad baja */
    HAL_NVIC_EnableIRQ(TIM1_TRG_COM_TIM11_IRQn);        /* Habilita TIM11 en el NVIC */
    if (HAL_TIM_Base_Start_IT(&htim11) != HAL_OK) {     /* UIE = 1 y CEN = 1 */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de config_tim11 */

/* ################################## UART ################################## */

/*
 * config_uart: USART2 en PA2/PA3 (AF7, tabla 9 del datasheet) a 115200 8N1 (RM0383 seccion 19,
 * USART_BRR en 19.3.4). DMA1 Stream5 Canal 4 = USART2_RX y DMA1 Stream6 Canal 4 = USART2_TX
 * (RM0383 tabla 27). La USART2 esta en APB1 (50 MHz).
 */
static void config_uart(void)                           /* Configura la consola */
{
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion de PA2 y PA3 */

    __HAL_RCC_USART2_CLK_ENABLE();                      /* Reloj de la USART2 (RCC_APB1ENR) */
    __HAL_RCC_GPIOA_CLK_ENABLE();                       /* Reloj del puerto A */
    __HAL_RCC_DMA1_CLK_ENABLE();                        /* Reloj de DMA1 */

    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;                 /* PA2 = TX, PA3 = RX */
    gpio.Mode = GPIO_MODE_AF_PP;                        /* Funcion alterna push-pull */
    gpio.Pull = GPIO_PULLUP;                            /* La linea serial en reposo esta en 1 */
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;                  /* Flancos limpios a 115200 */
    gpio.Alternate = GPIO_AF7_USART2;                   /* AF7 */
    HAL_GPIO_Init(GPIOA, &gpio);                        /* Escribe los registros del puerto A */

    hdma_usart2_rx.Instance = DMA1_Stream5;             /* Stream 5 de DMA1 */
    hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;        /* CHSEL = 4: USART2_RX */
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; /* DIR = 00: del DR a la RAM */
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;   /* El dato siempre sale del mismo DR */
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;       /* Cada byte cae en la siguiente casilla */
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* Bytes */
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* Bytes */
    hdma_usart2_rx.Init.Mode = DMA_NORMAL;              /* Se detiene al llenar el bloque */
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH;   /* Un byte recibido no puede esperar */
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* Modo directo */
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK) {      /* Escribe DMA_SxCR */
        error_fatal();                                  /* Sin consola no hay parcial */
    }                                                   /* Fin de la revision */
    __HAL_LINKDMA(&huart2, hdmarx, hdma_usart2_rx);     /* La USART y su DMA se apuntan entre si */

    hdma_usart2_tx.Instance = DMA1_Stream6;             /* Stream 6 de DMA1 */
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;        /* CHSEL = 4: USART2_TX */
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH; /* DIR = 01: de la RAM al DR */
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;   /* Todo se escribe en el mismo DR */
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;       /* Toma byte por byte del buffer */
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* Bytes */
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* Bytes */
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;              /* Un envio por llamada */
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_LOW;    /* Enviar puede esperar un poco */
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE; /* Modo directo */
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK) {      /* Escribe DMA_SxCR */
        error_fatal();                                  /* Sin consola no hay parcial */
    }                                                   /* Fin de la revision */
    __HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);     /* La USART y su DMA se apuntan entre si */

    huart2.Instance = USART2;                           /* Periferico */
    huart2.Init.BaudRate = UART_BAUDIOS;                /* 115200: el HAL calcula USART_BRR con PCLK1 */
    huart2.Init.WordLength = UART_WORDLENGTH_8B;        /* M = 0: 8 bits */
    huart2.Init.StopBits = UART_STOPBITS_1;             /* STOP = 00: 1 bit de parada */
    huart2.Init.Parity = UART_PARITY_NONE;              /* PCE = 0: sin paridad */
    huart2.Init.Mode = UART_MODE_TX_RX;                 /* TE = 1 y RE = 1 */
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;        /* Sin RTS/CTS */
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;    /* OVER8 = 0 */
    if (HAL_UART_Init(&huart2) != HAL_OK) {             /* Escribe CR1, CR2, CR3 y BRR */
        error_fatal();                                  /* Sin consola no hay parcial */
    }                                                   /* Fin de la revision */

    HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);          /* IDLE y errores de la USART2 */
    HAL_NVIC_EnableIRQ(USART2_IRQn);                    /* Habilita la USART2 en el NVIC */
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 2U, 0U);    /* Bloque de RX lleno */
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);              /* Habilita el stream de RX */
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 2U, 0U);    /* Fin del envio */
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);              /* Habilita el stream de TX */
}                                                       /* Fin de config_uart */

static void uart_iniciar_rx(void)                       /* Arma la DMA de RX en el bloque rx_indice_dma */
{
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rx_bloque[rx_indice_dma], RX_BLOQUE) == HAL_OK) { /* Avisa al llenarse o con IDLE */
        __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); /* Sin aviso de media transferencia: el HAL lo enciende */
    }                                                   /* Fin del arranque */
}                                                       /* Fin de uart_iniciar_rx */

static void uart_bloque_recibido(uint16_t tamano)       /* La DMA entrego un bloque (desde el callback) */
{
    uint8_t lleno = rx_indice_dma;                      /* Bloque que acaba de entregar la DMA */
    uint8_t otro = (uint8_t)(1U - lleno);               /* El otro bloque */

    rx_tamano[lleno] = tamano;                          /* Cuantos bytes trajo */
    rx_listo[lleno] = 1U;                               /* Desde ahora es de la FSM, la DMA no lo toca */
    if (rx_listo[otro] == 0U) {                         /* El otro bloque esta libre? */
        rx_indice_dma = otro;                           /* La recepcion sigue en el otro */
        uart_iniciar_rx();                              /* Sin perder bytes */
    } else {                                            /* Los dos estan ocupados */
        rx_pausada = 1U;                                /* La retoma uart_liberar_bloque() */
    }                                                   /* Fin del cambio de bloque */
}                                                       /* Fin de uart_bloque_recibido */

static void uart_liberar_bloque(void)                   /* La FSM termino con el bloque rx_lectura */
{
    uint8_t reanudar = 0U;                              /* Copia de rx_pausada */

    __disable_irq();                                    /* Liberar y leer la pausa sin que entre el callback en medio */
    rx_listo[rx_lectura] = 0U;                          /* El bloque vuelve a estar libre */
    reanudar = rx_pausada;                              /* La recepcion estaba detenida? */
    rx_pausada = 0U;                                    /* Ya se va a atender */
    __enable_irq();                                     /* Vuelven las interrupciones */
    if (reanudar != 0U) {                               /* Estaba detenida? */
        rx_indice_dma = rx_lectura;                     /* La DMA retoma en el bloque recien liberado */
        uart_iniciar_rx();                              /* Arranca de nuevo */
    }                                                   /* Fin de la reanudacion */
    rx_lectura = (uint8_t)(1U - rx_lectura);            /* El siguiente bloque en llenarse es el otro */
    rx_posicion = 0U;                                   /* Se empieza desde su primer byte */
}                                                       /* Fin de uart_liberar_bloque */

static void uart_enviar(const char *texto)              /* Agrega un texto a la cola */
{
    uart_enviar_bytes((const uint8_t *)texto, (uint16_t)strlen(texto)); /* Mide el largo y lo agrega */
}                                                       /* Fin de uart_enviar */

static void uart_enviar_bytes(const uint8_t *datos, uint16_t largo) /* Agrega bytes a la cola */
{
    if (largo > uart_espacio_libre()) {                 /* No cabe completo? */
        return;                                         /* Se descarta entero para no mandar mensajes cortados */
    }                                                   /* Fin de la revision */
    memcpy(&tx_cola[tx_largo], datos, largo);           /* Copia al final de la cola */
    tx_largo = (uint16_t)(tx_largo + largo);            /* La cola crece */
}                                                       /* Fin de uart_enviar_bytes */

static uint16_t uart_espacio_libre(void)                /* Bytes libres en la cola */
{
    return (uint16_t)(TX_COLA - tx_largo);              /* Capacidad menos lo ocupado */
}                                                       /* Fin de uart_espacio_libre */

static void uart_vaciar_cola(void)                      /* Arranca el envio de la cola */
{
    memcpy(tx_dma, tx_cola, tx_largo);                  /* La DMA lee una copia: la cola puede seguir creciendo */
    tx_ocupado = 1U;                                    /* Antes de arrancar, por si el aviso de fin llega enseguida */
    if (HAL_UART_Transmit_DMA(&huart2, tx_dma, tx_largo) == HAL_OK) { /* Arranco la DMA? */
        tx_largo = 0U;                                  /* La cola queda vacia */
    } else {                                            /* No arranco */
        tx_ocupado = 0U;                                /* La cola se conserva y se reintenta luego */
    }                                                   /* Fin del arranque */
}                                                       /* Fin de uart_vaciar_cola */

/* ################################ COMANDOS ################################ */

static uint8_t linea_agregar_byte(uint8_t byte)         /* Agrega un byte a la linea; 1 si fue Enter */
{
    static uint8_t anterior = 0U;                       /* Byte anterior, para juntar \r\n en un solo Enter */

    if ((byte == '\n') && (anterior == '\r')) {         /* Es el \n del mismo Enter? */
        anterior = byte;                                /* Se recuerda */
        return 0U;                                      /* Se ignora */
    }                                                   /* Fin de \r\n */
    anterior = byte;                                    /* Se recuerda para el siguiente */
    if ((byte == '\r') || (byte == '\n')) {             /* Se presiono Enter? */
        uart_enviar("\r\n");                            /* Baja de linea en la terminal */
        return 1U;                                      /* La linea esta completa */
    }                                                   /* Fin del Enter */
    if ((byte == 0x08U) || (byte == 0x7FU)) {           /* Backspace (BS o DEL, segun la terminal)? */
        if (linea_largo > 0U) {                         /* Hay algo que borrar? */
            linea_largo--;                              /* Se descarta el ultimo caracter */
            uart_enviar("\b \b");                       /* Atras, espacio encima y atras: se borra en pantalla */
        }                                               /* Fin del borrado */
        return 0U;                                      /* No es Enter */
    }                                                   /* Fin del Backspace */
    if (linea_largo < LINEA_MAX) {                      /* Cabe en la linea? */
        linea[linea_largo] = (char)byte;                /* Se guarda */
        linea_largo++;                                  /* La linea crece */
        uart_enviar_bytes(&byte, 1U);                   /* Eco: screen no muestra lo que se escribe */
    } else {                                            /* No cabe */
        linea_muy_larga = 1U;                           /* Se avisa al llegar el Enter */
    }                                                   /* Fin de la revision */
    return 0U;                                          /* Aun no hay Enter */
}                                                       /* Fin de linea_agregar_byte */

static void linea_ejecutar(void)                        /* Parte la linea en palabras y ejecuta */
{
    char *palabras[MAX_PALABRAS];                       /* Inicio de cada palabra dentro de linea */
    uint8_t cantidad = 0U;                              /* Palabras encontradas */
    uint8_t demasiadas = 0U;                            /* 1 si hay mas de MAX_PALABRAS */
    char *cursor = linea;                               /* Recorre la linea */

    if (linea_muy_larga != 0U) {                        /* Se paso de LINEA_MAX? */
        uart_enviar("error: linea muy larga\r\n");      /* Se avisa y no se ejecuta */
    } else {                                            /* La linea es valida */
        linea[linea_largo] = '\0';                      /* Desde aqui linea es un string de C */
        while (*cursor != '\0') {                       /* Recorre hasta el final */
            if ((*cursor == ' ') || (*cursor == '\t')) { /* Separador? */
                *cursor = '\0';  /* Corta la palabra anterior */
                cursor++;                               /* Sigue */
            } else if (cantidad == MAX_PALABRAS) {      /* Ya no caben mas palabras? */
                demasiadas = 1U;                        /* Se avisa */
                break;                                  /* No se sigue recorriendo */
            } else {                                    /* Empieza una palabra */
                palabras[cantidad] = cursor;            /* Guarda donde empieza */
                cantidad++;                             /* Una palabra mas */
                while ((*cursor != '\0') && (*cursor != ' ') && (*cursor != '\t')) { /* Salta hasta su final */
                    cursor++;                           /* Siguiente caracter */
                }                                       /* Fin de la palabra */
            }                                           /* Fin de la revision del caracter */
        }                                               /* Fin del recorrido */
        if (demasiadas != 0U) {                         /* Sobraron palabras? */
            uart_enviar("error: demasiados argumentos\r\n"); /* Se avisa */
        } else if (cantidad > 0U) {                     /* Una linea en blanco no hace nada */
            ejecutar_comando(cantidad, palabras);       /* Busca y ejecuta el comando */
        }                                               /* Fin de la ejecucion */
    }                                                   /* Fin de la revision de largo */
    linea_largo = 0U;                                   /* La linea queda vacia */
    linea_muy_larga = 0U;                               /* Para el siguiente comando */
    uart_enviar("> ");                                  /* Indicador para el siguiente comando */
}                                                       /* Fin de linea_ejecutar */

static void ejecutar_comando(uint8_t argc, char *argv[]) /* argv[0] es el nombre del comando */
{
    if (strcmp(argv[0], "help") == 0) {                 /* help */
        cmd_help(argc, argv);                           /* Lista de comandos */
    } else if (strcmp(argv[0], "info") == 0) {          /* info */
        cmd_info(argc, argv);                           /* Relojes y modulos */
    } else if (strcmp(argv[0], "mco") == 0) {           /* mco */
        cmd_mco(argc, argv);                            /* Fuente del MCO1 */
    } else if (strcmp(argv[0], "mcodiv") == 0) {        /* mcodiv */
        cmd_mcodiv(argc, argv);                         /* Preescaler del MCO1 */
    } else if (strcmp(argv[0], "rtc") == 0) {           /* rtc */
        cmd_rtc(argc, argv);                            /* Lectura del RTC */
    } else if (strcmp(argv[0], "settime") == 0) {       /* settime */
        cmd_settime(argc, argv);                        /* Ajuste de la hora */
    } else if (strcmp(argv[0], "setdate") == 0) {       /* setdate */
        cmd_setdate(argc, argv);                        /* Ajuste de la fecha */
    } else if (strcmp(argv[0], "rtcrun") == 0) {        /* rtcrun */
        cmd_rtcrun(argc, argv);                         /* Arranca o detiene el RTC */
    } else if (strcmp(argv[0], "acc") == 0) {           /* acc */
        cmd_acc(argc, argv);                            /* Ultima lectura del MPU */
    } else if (strcmp(argv[0], "capture") == 0) {       /* capture */
        cmd_capture(argc, argv);                        /* Captura de 512 muestras */
    } else if (strcmp(argv[0], "dump") == 0) {          /* dump */
        cmd_dump(argc, argv);                           /* Envio del CSV */
    } else if (strcmp(argv[0], "color") == 0) {         /* color */
        cmd_color(argc, argv);                          /* Toda la cinta de un color */
    } else if (strcmp(argv[0], "led") == 0) {           /* led */
        cmd_led(argc, argv);                            /* Un solo LED */
    } else if (strcmp(argv[0], "bright") == 0) {        /* bright */
        cmd_bright(argc, argv);                         /* Brillo global */
    } else if (strcmp(argv[0], "off") == 0) {           /* off */
        cmd_off(argc, argv);                            /* Apaga la cinta */
    } else if (strcmp(argv[0], "modo") == 0) {          /* modo */
        cmd_modo(argc, argv);                           /* Manual o nivel */
    } else {                                            /* Ninguno coincide */
        uart_enviar("error: comando desconocido, escriba help\r\n"); /* Se avisa */
    }                                                   /* Fin de la busqueda */
}                                                       /* Fin de ejecutar_comando */

static uint8_t leer_numero(const char *texto, int32_t minimo, int32_t maximo, int32_t *valor) /* Valida un numero */
{
    char *fin = NULL;                                   /* strtol deja aqui donde dejo de leer */
    long numero = strtol(texto, &fin, 10);              /* Convierte en base 10 */

    if ((fin == texto) || (*fin != '\0')) {             /* No habia digitos o sobran letras? */
        return 0U;                                      /* No es un numero */
    }                                                   /* Fin de la revision del texto */
    if ((numero < minimo) || (numero > maximo)) {       /* Fuera del rango permitido? */
        return 0U;                                      /* Se rechaza */
    }                                                   /* Fin de la revision del rango */
    *valor = (int32_t)numero;  /* Numero valido */
    return 1U;                                          /* Exito */
}                                                       /* Fin de leer_numero */

static void cmd_help(uint8_t argc, char *argv[])        /* help */
{
    uart_enviar("Comandos:\r\n");                       /* Titulo */
    uart_enviar(" help                    esta lista\r\n"); /* help */
    uart_enviar(" info                    relojes y estado de los modulos\r\n"); /* info */
    uart_enviar(" mco <hsi|lse|hse|pll>   fuente del MCO1 (PA8)\r\n"); /* mco */
    uart_enviar(" mcodiv <1..5>           preescaler del MCO1\r\n"); /* mcodiv */
    uart_enviar(" rtc                     fecha y hora del DS1307\r\n"); /* rtc */
    uart_enviar(" settime <hh> <mm> <ss>  ajusta la hora (24 h)\r\n"); /* settime */
    uart_enviar(" setdate <dd> <mm> <aa>  ajusta la fecha\r\n"); /* setdate */
    uart_enviar(" rtcrun <on|off>         arranca o detiene el reloj\r\n"); /* rtcrun */
    uart_enviar(" acc                     ultima lectura del MPU-6050\r\n"); /* acc */
    uart_enviar(" capture                 512 muestras a 1 kHz\r\n"); /* capture */
    uart_enviar(" dump                    envia la captura en CSV\r\n"); /* dump */
    uart_enviar(" color <r> <g> <b>       toda la cinta (0..255)\r\n"); /* color */
    uart_enviar(" led <1..4> <r> <g> <b>  un LED (0..255)\r\n"); /* led */
    uart_enviar(" bright <0..100>         brillo global en %\r\n"); /* bright */
    uart_enviar(" off                     apaga la cinta\r\n"); /* off */
    uart_enviar(" modo <manual|nivel>     modo de la cinta\r\n"); /* modo */
}                                                       /* Fin de cmd_help */

static void cmd_info(uint8_t argc, char *argv[])        /* info */
{
    char texto[96];                                     /* Mensaje armado */

    (void)snprintf(texto, sizeof texto, "SYSCLK %lu Hz, HCLK %lu Hz\r\n", /* Frecuencias del nucleo */
                   (unsigned long)HAL_RCC_GetSysClockFreq(), (unsigned long)HAL_RCC_GetHCLKFreq()); /* Leidas del RCC */
    uart_enviar(texto);                                 /* A la cola */
    (void)snprintf(texto, sizeof texto, "PCLK1 %lu Hz (timers x2), PCLK2 %lu Hz\r\n", /* Frecuencias de los buses */
                   (unsigned long)HAL_RCC_GetPCLK1Freq(), (unsigned long)HAL_RCC_GetPCLK2Freq()); /* Leidas del RCC */
    uart_enviar(texto);                                 /* A la cola */
    (void)snprintf(texto, sizeof texto, "MCO1: %s /%u = %lu Hz en PA8\r\n", /* Configuracion del MCO1 */
                   mco_nombres[mco_fuente], (unsigned)mco_divisor, (unsigned long)mco_frecuencia()); /* Fuente, divisor y resultado */
    uart_enviar(texto);                                 /* A la cola */
    (void)snprintf(texto, sizeof texto, "OLED %s, MPU %s, RTC %s, LSE %s\r\n", /* Estado de los modulos */
                   oled_ok ? "ok" : "falla", mpu_ok ? "ok" : "falla", rtc_ok ? "ok" : "falla", lse_ok ? "ok" : "falla"); /* ok o falla */
    uart_enviar(texto);                                 /* A la cola */
    (void)snprintf(texto, sizeof texto, "recuperaciones: I2C1 %lu, MPU %lu, OLED %lu, UART %lu\r\n", /* Contadores de recuperacion */
                   (unsigned long)recuperaciones_i2c1, (unsigned long)recuperaciones_mpu, /* Bus I2C1 y MPU */
                   (unsigned long)recuperaciones_oled, (unsigned long)recuperaciones_uart); /* OLED y USART2 */
    uart_enviar(texto);                                 /* A la cola */
}                                                       /* Fin de cmd_info */

static void cmd_mco(uint8_t argc, char *argv[])         /* mco <hsi|lse|hse|pll> */
{
    char texto[64];                                     /* Mensaje armado */
    uint8_t i = 0U;                                     /* Recorre la tabla de nombres */

    if (argc != 2U) {                                   /* Falta o sobra el argumento? */
        uart_enviar("error: uso mco <hsi|lse|hse|pll>\r\n"); /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    while ((i < (uint8_t)NUM_FUENTES_MCO) && (strcmp(argv[1], mco_nombres[i]) != 0)) { /* Busca el nombre */
        i++;                                            /* Siguiente fuente */
    }                                                   /* Fin de la busqueda */
    if (i == (uint8_t)NUM_FUENTES_MCO) {                /* No coincidio ninguno? */
        uart_enviar("error: fuente invalida, use hsi, lse, hse o pll\r\n"); /* Se avisa */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    if (((fuente_mco_t)i == MCO_LSE) && (lse_ok == 0U)) { /* Se pidio el LSE y no arranco? */
        uart_enviar("error: el LSE no arranco\r\n");    /* Se avisa */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    mco_fuente = (fuente_mco_t)i;                       /* Nueva fuente */
    mco_aplicar();                                      /* Se escribe en RCC_CFGR */
    (void)snprintf(texto, sizeof texto, "mco1: %s /%u = %lu Hz en PA8\r\n", /* Confirmacion */
                   mco_nombres[mco_fuente], (unsigned)mco_divisor, (unsigned long)mco_frecuencia()); /* Lo que se debe medir */
    uart_enviar(texto);                                 /* A la cola */
}                                                       /* Fin de cmd_mco */

static void cmd_mcodiv(uint8_t argc, char *argv[])      /* mcodiv <1..5> */
{
    char texto[64];                                     /* Mensaje armado */
    int32_t valor = 0;                                  /* Divisor pedido */

    if ((argc != 2U) || (leer_numero(argv[1], 1, 5, &valor) == 0U)) { /* Uso incorrecto o fuera de 1..5? */
        uart_enviar("error: uso mcodiv <1..5>\r\n");    /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    mco_divisor = (uint8_t)valor;                       /* Nuevo preescaler */
    mco_aplicar();                                      /* Se escribe en RCC_CFGR */
    (void)snprintf(texto, sizeof texto, "mco1: %s /%u = %lu Hz en PA8\r\n", /* Confirmacion */
                   mco_nombres[mco_fuente], (unsigned)mco_divisor, (unsigned long)mco_frecuencia()); /* Lo que se debe medir */
    uart_enviar(texto);                                 /* A la cola */
}                                                       /* Fin de cmd_mcodiv */

static void cmd_rtc(uint8_t argc, char *argv[])         /* rtc */
{
    static const char *const nombres_dia[8] = {"?", "lun", "mar", "mie", "jue", "vie", "sab", "dom"}; /* Indice 1 = lunes */
    char texto[80];                                     /* Mensaje armado */

    rtc_leer();                                         /* Lectura fresca, no la de hace 200 ms */
    if (rtc_ok == 0U) {                                 /* No respondio? */
        uart_enviar("error: RTC no responde\r\n");      /* Se avisa */
        return;                                         /* No hay nada que mostrar */
    }                                                   /* Fin de la revision */
    (void)snprintf(texto, sizeof texto, "rtc: %s %02u/%02u/20%02u %02u:%02u:%02u, %s\r\n", /* Fecha y hora */
                   nombres_dia[(rtc_dia_semana <= 7U) ? rtc_dia_semana : 0U], /* Dia de la semana */
                   (unsigned)rtc_dia, (unsigned)rtc_mes, (unsigned)rtc_anio, /* Fecha */
                   (unsigned)rtc_hora, (unsigned)rtc_minuto, (unsigned)rtc_segundo, /* Hora */
                   (rtc_detenido != 0U) ? "detenido" : "corriendo"); /* Bit CH */
    uart_enviar(texto);                                 /* A la cola */
}                                                       /* Fin de cmd_rtc */

static void cmd_settime(uint8_t argc, char *argv[])     /* settime <hh> <mm> <ss> */
{
    int32_t hora = 0;                                   /* Hora pedida */
    int32_t minuto = 0;                                 /* Minuto pedido */
    int32_t segundo = 0;                                /* Segundo pedido */
    uint8_t datos[3];                                   /* Registros 0x00 a 0x02 */

    if ((argc != 4U) || (leer_numero(argv[1], 0, 23, &hora) == 0U) || /* Hora de 0 a 23 */
        (leer_numero(argv[2], 0, 59, &minuto) == 0U) || (leer_numero(argv[3], 0, 59, &segundo) == 0U)) { /* Minuto y segundo de 0 a 59 */
        uart_enviar("error: uso settime <0..23> <0..59> <0..59>\r\n"); /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    datos[0] = binario_a_bcd((uint8_t)segundo);         /* Segundos con CH = 0: el reloj arranca */
    datos[1] = binario_a_bcd((uint8_t)minuto);          /* Minutos */
    datos[2] = binario_a_bcd((uint8_t)hora);            /* Horas con el bit 6 en 0: formato de 24 h */
    if (rtc_escribir(RTC_REG_SEGUNDOS, datos, 3U) == 0U) { /* No respondio? */
        uart_enviar("error: RTC no responde\r\n");      /* Se avisa */
        return;                                         /* No se confirma */
    }                                                   /* Fin de la revision */
    uart_enviar("settime: hora ajustada, reloj corriendo\r\n"); /* Confirmacion */
}                                                       /* Fin de cmd_settime */

static void cmd_setdate(uint8_t argc, char *argv[])     /* setdate <dd> <mm> <aa> */
{
    int32_t dia = 0;                                    /* Dia pedido */
    int32_t mes = 0;                                    /* Mes pedido */
    int32_t anio = 0;                                   /* Ano pedido (00 a 99) */
    uint8_t datos[4];                                   /* Registros 0x03 a 0x06 */

    if ((argc != 4U) || (leer_numero(argv[2], 1, 12, &mes) == 0U) || /* Mes de 1 a 12 */
        (leer_numero(argv[3], 0, 99, &anio) == 0U) ||   /* Ano de 00 a 99 */
        (leer_numero(argv[1], 1, dias_del_mes((uint8_t)mes, (uint8_t)anio), &dia) == 0U)) { /* Dia valido para ese mes */
        uart_enviar("error: uso setdate <dd> <mm> <aa>, con una fecha valida\r\n"); /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    datos[0] = calcular_dia_semana((uint8_t)dia, (uint8_t)mes, (uint8_t)anio); /* Dia de la semana calculado */
    datos[1] = binario_a_bcd((uint8_t)dia);             /* Dia del mes */
    datos[2] = binario_a_bcd((uint8_t)mes);             /* Mes */
    datos[3] = binario_a_bcd((uint8_t)anio);            /* Ano */
    if (rtc_escribir(RTC_REG_DIA_SEMANA, datos, 4U) == 0U) { /* No respondio? */
        uart_enviar("error: RTC no responde\r\n");      /* Se avisa */
        return;                                         /* No se confirma */
    }                                                   /* Fin de la revision */
    uart_enviar("setdate: fecha ajustada\r\n");         /* Confirmacion */
}                                                       /* Fin de cmd_setdate */

static void cmd_rtcrun(uint8_t argc, char *argv[])      /* rtcrun <on|off> */
{
    uint8_t segundos = 0U;                              /* Registro 0x00 leido */

    if ((argc != 2U) || ((strcmp(argv[1], "on") != 0) && (strcmp(argv[1], "off") != 0))) { /* Uso incorrecto? */
        uart_enviar("error: uso rtcrun <on|off>\r\n");  /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    if (HAL_I2C_Mem_Read(&hi2c2, RTC_DIRECCION, RTC_REG_SEGUNDOS, I2C_MEMADD_SIZE_8BIT, &segundos, 1U, I2C_TIMEOUT_MS) != HAL_OK) { /* Lee los segundos actuales */
        rtc_ok = 0U;                                    /* No respondio */
        uart_enviar("error: RTC no responde\r\n");      /* Se avisa */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la lectura */
    if (strcmp(argv[1], "on") == 0) {                   /* Arrancar? */
        segundos &= (uint8_t)~RTC_BIT_CH;               /* CH = 0: el oscilador corre */
    } else {                                            /* Detener */
        segundos |= RTC_BIT_CH;                         /* CH = 1: el oscilador se detiene */
    }                                                   /* Fin del cambio del bit */
    if (rtc_escribir(RTC_REG_SEGUNDOS, &segundos, 1U) == 0U) { /* Se escribe sin tocar los segundos */
        uart_enviar("error: RTC no responde\r\n");      /* Se avisa */
        return;                                         /* No se confirma */
    }                                                   /* Fin de la escritura */
    uart_enviar(((segundos & RTC_BIT_CH) != 0U) ? "rtcrun: reloj detenido\r\n" : "rtcrun: reloj corriendo\r\n"); /* Confirmacion */
}                                                       /* Fin de cmd_rtcrun */

static void cmd_acc(uint8_t argc, char *argv[])         /* acc */
{
    char texto[96];                                     /* Mensaje armado */
    char x[8];                                          /* X en g */
    char y[8];                                          /* Y en g */
    char z[8];                                          /* Z en g */

    if (mpu_ok == 0U) {                                 /* El MPU no respondio al arrancar? */
        uart_enviar("error: MPU-6050 no responde\r\n"); /* Se avisa */
        return;                                         /* No hay datos */
    }                                                   /* Fin de la revision */
    formatear_g(x, sizeof x, acc_x);                    /* X a texto */
    formatear_g(y, sizeof y, acc_y);                    /* Y a texto */
    formatear_g(z, sizeof z, acc_z);                    /* Z a texto */
    (void)snprintf(texto, sizeof texto, "acc: x=%s g y=%s g z=%s g (cuentas %d %d %d)\r\n", /* En g y en cuentas */
                   x, y, z, (int)acc_x, (int)acc_y, (int)acc_z); /* Valores */
    uart_enviar(texto);                                 /* A la cola */
}                                                       /* Fin de cmd_acc */

static void cmd_capture(uint8_t argc, char *argv[])     /* capture */
{
    if (mpu_ok == 0U) {                                 /* El MPU no respondio al arrancar? */
        uart_enviar("error: MPU-6050 no responde\r\n"); /* Se avisa */
    } else if ((captura_solicitada != 0U) || (captura_activa != 0U)) { /* Ya hay una en curso? */
        uart_enviar("error: ya hay una captura en curso\r\n"); /* Se avisa */
    } else if (dump_activo != 0U) {                     /* Se esta enviando la anterior? */
        uart_enviar("error: espere a que termine el dump\r\n"); /* No se pisan los datos */
    } else {                                            /* Todo en orden */
        captura_solicitada = 1U;                        /* Arranca cuando la OLED muestre CAPTURANDO y I2C1 quede libre */
        captura_anunciada = 0U;                         /* Aun no se ha mostrado */
        oled_pendiente = 1U;                            /* Se redibuja ya, sin esperar los 200 ms */
        uart_enviar("capture: 512 muestras a 1 kHz, espere...\r\n"); /* Confirmacion */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de cmd_capture */

static void cmd_dump(uint8_t argc, char *argv[])        /* dump */
{
    if (hay_captura == 0U) {                            /* Nunca se ha capturado? */
        uart_enviar("error: no hay datos, use capture primero\r\n"); /* Se avisa */
    } else if ((captura_solicitada != 0U) || (captura_activa != 0U)) { /* Se esta capturando? */
        uart_enviar("error: hay una captura en curso\r\n"); /* Se avisa */
    } else if (dump_activo != 0U) {                     /* Ya se esta enviando? */
        uart_enviar("error: ya hay un dump en curso\r\n"); /* Se avisa */
    } else {                                            /* Todo en orden */
        uart_enviar("n,ax,ay,az\r\n");                  /* Encabezado del CSV */
        dump_indice = 0U;                               /* Desde la primera muestra */
        dump_activo = 1U;                               /* La FSM envia las lineas por partes */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de cmd_dump */

static void cmd_color(uint8_t argc, char *argv[])       /* color <r> <g> <b> */
{
    int32_t rojo = 0;                                   /* Rojo pedido */
    int32_t verde = 0;                                  /* Verde pedido */
    int32_t azul = 0;                                   /* Azul pedido */

    if (modo_cinta != MODO_MANUAL) {                    /* La cinta la maneja el MPU? */
        uart_enviar("error: la cinta esta en modo nivel, use modo manual\r\n"); /* Se avisa */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision del modo */
    if ((argc != 4U) || (leer_numero(argv[1], 0, 255, &rojo) == 0U) || /* Rojo de 0 a 255 */
        (leer_numero(argv[2], 0, 255, &verde) == 0U) || (leer_numero(argv[3], 0, 255, &azul) == 0U)) { /* Verde y azul de 0 a 255 */
        uart_enviar("error: uso color <0..255> <0..255> <0..255>\r\n"); /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    cinta_llenar((uint8_t)rojo, (uint8_t)verde, (uint8_t)azul); /* Todos los LEDs */
    uart_enviar("color: ok\r\n");                       /* Confirmacion */
}                                                       /* Fin de cmd_color */

static void cmd_led(uint8_t argc, char *argv[])         /* led <1..4> <r> <g> <b> */
{
    int32_t numero = 0;                                 /* LED pedido */
    int32_t rojo = 0;                                   /* Rojo pedido */
    int32_t verde = 0;                                  /* Verde pedido */
    int32_t azul = 0;                                   /* Azul pedido */

    if (modo_cinta != MODO_MANUAL) {                    /* La cinta la maneja el MPU? */
        uart_enviar("error: la cinta esta en modo nivel, use modo manual\r\n"); /* Se avisa */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision del modo */
    if ((argc != 5U) || (leer_numero(argv[1], 1, (int32_t)CINTA_NUM_LEDS, &numero) == 0U) || /* LED de 1 a 4 */
        (leer_numero(argv[2], 0, 255, &rojo) == 0U) || (leer_numero(argv[3], 0, 255, &verde) == 0U) || /* Rojo y verde */
        (leer_numero(argv[4], 0, 255, &azul) == 0U)) {  /* Azul */
        uart_enviar("error: uso led <1..4> <0..255> <0..255> <0..255>\r\n"); /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    cinta_rgb[numero - 1][0] = (uint8_t)rojo;           /* El usuario cuenta desde 1, el arreglo desde 0 */
    cinta_rgb[numero - 1][1] = (uint8_t)verde;          /* Verde */
    cinta_rgb[numero - 1][2] = (uint8_t)azul;           /* Azul */
    cinta_pendiente = 1U;                               /* Hay que enviar */
    uart_enviar("led: ok\r\n");                         /* Confirmacion */
}                                                       /* Fin de cmd_led */

static void cmd_bright(uint8_t argc, char *argv[])      /* bright <0..100> */
{
    int32_t valor = 0;                                  /* Brillo pedido */

    if ((argc != 2U) || (leer_numero(argv[1], 0, 100, &valor) == 0U)) { /* Uso incorrecto o fuera de rango? */
        uart_enviar("error: uso bright <0..100>\r\n");  /* Se explica el uso */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision */
    brillo = (uint8_t)valor;                            /* Nuevo brillo, vale en los dos modos */
    cinta_pendiente = 1U;                               /* Hay que enviar */
    oled_pendiente = 1U;                                /* La OLED muestra el brillo */
    uart_enviar("bright: ok\r\n");                      /* Confirmacion */
}                                                       /* Fin de cmd_bright */

static void cmd_off(uint8_t argc, char *argv[])         /* off */
{
    if (modo_cinta != MODO_MANUAL) {                    /* La cinta la maneja el MPU? */
        uart_enviar("error: la cinta esta en modo nivel, use modo manual\r\n"); /* Se avisa */
        return;                                         /* No se cambia nada */
    }                                                   /* Fin de la revision del modo */
    cinta_llenar(0U, 0U, 0U);                           /* Todos los LEDs en negro */
    uart_enviar("off: cinta apagada\r\n");              /* Confirmacion */
}                                                       /* Fin de cmd_off */

static void cmd_modo(uint8_t argc, char *argv[])        /* modo <manual|nivel> */
{
    if ((argc == 2U) && (strcmp(argv[1], "manual") == 0)) { /* Pasar a manual? */
        modo_cinta = MODO_MANUAL;                       /* Los comandos vuelven a mandar */
        cinta_llenar(0U, 0U, 0U);                       /* Arranca apagada */
        uart_enviar("modo: manual\r\n");                /* Confirmacion */
    } else if ((argc == 2U) && (strcmp(argv[1], "nivel") == 0)) { /* Pasar a nivel? */
        if (mpu_ok == 0U) {                             /* Sin MPU no hay nivel */
            uart_enviar("error: MPU-6050 no responde\r\n"); /* Se avisa */
            return;                                     /* Se queda en manual */
        }                                               /* Fin de la revision */
        modo_cinta = MODO_NIVEL;                        /* La cinta la mueve el MPU */
        cinta_llenar(0U, 0U, 0U);                       /* Hasta la siguiente lectura queda apagada */
        uart_enviar("modo: nivel\r\n");                 /* Confirmacion */
    } else {                                            /* Uso incorrecto */
        uart_enviar("error: uso modo <manual|nivel>\r\n"); /* Se explica el uso */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de cmd_modo */

/* ################################## I2C ################################### */

/*
 * config_i2c1: I2C1 maestro a 400 kHz (RM0383 seccion 18: I2C_CR2.FREQ, I2C_CCR con F/S = 1 y
 * DUTY = 0, I2C_TRISE). PB6 = SCL y PB7 = SDA en AF4 (tabla 9 del datasheet), open-drain sin
 * pull-ups internos. DMA1 Stream0 Canal 1 = I2C1_RX y DMA1 Stream7 Canal 1 = I2C1_TX
 * (RM0383 tabla 27). En las funciones _DMA el HAL envia el inicio, la direccion del esclavo y
 * el registro en espera activa (~0.1 ms a 400 kHz) y despues la DMA mueve los datos. La
 * interrupcion EV de I2C1 cierra las escrituras (BTF -> STOP) y la ER reporta NACK y errores.
 */
static void config_i2c1(void)                           /* Configura el bus del MPU y la OLED */
{
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion de PB6 y PB7 */

    __HAL_RCC_GPIOB_CLK_ENABLE();                       /* Reloj del puerto B */
    __HAL_RCC_I2C1_CLK_ENABLE();                        /* Reloj de I2C1 (RCC_APB1ENR) */
    __HAL_RCC_DMA1_CLK_ENABLE();                        /* Reloj de DMA1 */

    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;                 /* PB6 = SCL, PB7 = SDA */
    gpio.Mode = GPIO_MODE_AF_OD;                        /* I2C es open-drain: nadie fuerza un 1 */
    gpio.Pull = GPIO_NOPULL;                            /* Los pull-ups los traen los modulos (a 3.3 V) */
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;             /* Flancos rapidos para 400 kHz */
    gpio.Alternate = GPIO_AF4_I2C1;                     /* AF4 */
    HAL_GPIO_Init(GPIOB, &gpio);                        /* Escribe los registros del puerto B */

    hdma_i2c1_rx.Instance = DMA1_Stream0;               /* Stream 0 de DMA1 */
    hdma_i2c1_rx.Init.Channel = DMA_CHANNEL_1;          /* CHSEL = 1: I2C1_RX */
    hdma_i2c1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY; /* Del DR a la RAM */
    hdma_i2c1_rx.Init.PeriphInc = DMA_PINC_DISABLE;     /* Siempre el mismo DR */
    hdma_i2c1_rx.Init.MemInc = DMA_MINC_ENABLE;         /* Un byte detras de otro */
    hdma_i2c1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* Bytes */
    hdma_i2c1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* Bytes */
    hdma_i2c1_rx.Init.Mode = DMA_NORMAL;                /* Una lectura por llamada */
    hdma_i2c1_rx.Init.Priority = DMA_PRIORITY_HIGH;     /* La muestra de 1 kHz manda */
    hdma_i2c1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;  /* Modo directo */
    if (HAL_DMA_Init(&hdma_i2c1_rx) != HAL_OK) {        /* Escribe DMA_SxCR */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
    __HAL_LINKDMA(&hi2c1, hdmarx, hdma_i2c1_rx);        /* I2C1 y su DMA se apuntan entre si */

    hdma_i2c1_tx.Instance = DMA1_Stream7;               /* Stream 7 de DMA1 (el 6 lo usa la USART2) */
    hdma_i2c1_tx.Init.Channel = DMA_CHANNEL_1;          /* CHSEL = 1: I2C1_TX */
    hdma_i2c1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH; /* De la RAM al DR */
    hdma_i2c1_tx.Init.PeriphInc = DMA_PINC_DISABLE;     /* Siempre el mismo DR */
    hdma_i2c1_tx.Init.MemInc = DMA_MINC_ENABLE;         /* Recorre el framebuffer */
    hdma_i2c1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* Bytes */
    hdma_i2c1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* Bytes */
    hdma_i2c1_tx.Init.Mode = DMA_NORMAL;                /* Un cuadro por llamada */
    hdma_i2c1_tx.Init.Priority = DMA_PRIORITY_LOW;      /* La pantalla puede esperar */
    hdma_i2c1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;  /* Modo directo */
    if (HAL_DMA_Init(&hdma_i2c1_tx) != HAL_OK) {        /* Escribe DMA_SxCR */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
    __HAL_LINKDMA(&hi2c1, hdmatx, hdma_i2c1_tx);        /* I2C1 y su DMA se apuntan entre si */

    hi2c1.Instance = I2C1;                              /* Periferico */
    hi2c1.Init.ClockSpeed = 400000U;                    /* Fast mode: el HAL calcula CCR con PCLK1 = 50 MHz */
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;             /* DUTY = 0: tlow/thigh = 2 */
    hi2c1.Init.OwnAddress1 = 0U;                        /* Es maestro, no necesita direccion propia */
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT; /* Direcciones de 7 bits */
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; /* Sin segunda direccion */
    hi2c1.Init.OwnAddress2 = 0U;                        /* No se usa */
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; /* Sin llamada general */
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;   /* Los esclavos pueden estirar SCL */
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {               /* Escribe CR1, CR2, CCR y TRISE */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */

    HAL_NVIC_SetPriority(I2C1_EV_IRQn, 2U, 0U);         /* Eventos: cierre de las escrituras por DMA */
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);                   /* Habilita I2C1_EV en el NVIC */
    HAL_NVIC_SetPriority(I2C1_ER_IRQn, 2U, 0U);         /* Errores: NACK, perdida de arbitraje */
    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);                   /* Habilita I2C1_ER en el NVIC */
    HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 2U, 0U);    /* Fin de la lectura */
    HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);              /* Habilita el stream de RX */
    HAL_NVIC_SetPriority(DMA1_Stream7_IRQn, 2U, 0U);    /* Fin de la escritura */
    HAL_NVIC_EnableIRQ(DMA1_Stream7_IRQn);              /* Habilita el stream de TX */
}                                                       /* Fin de config_i2c1 */

/*
 * i2c1_recuperar: saca a I2C1 de un bloqueo sin presionar NRST. Aborta las DMA (RM0383
 * seccion 9: EN = 0 en DMA_SxCR), reinicia el periferico con I2C1RST de RCC_APB1RSTR
 * (seccion 6.3.7), que borra un BUSY pegado, hace el bus clear y vuelve a llamar a
 * config_i2c1(). Libera las banderas para que el siguiente tick y refresco sigan normal.
 */
static void i2c1_recuperar(void)                        /* Recupera el bus del MPU y la OLED */
{
    HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);                  /* Nada del HAL de I2C1 corre mientras se recupera */
    HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);                  /* Errores */
    HAL_NVIC_DisableIRQ(DMA1_Stream0_IRQn);             /* DMA de RX */
    HAL_NVIC_DisableIRQ(DMA1_Stream7_IRQn);             /* DMA de TX */
    (void)HAL_DMA_Abort(&hdma_i2c1_rx);                 /* Detiene la lectura en curso (si no habia, no pasa nada) */
    (void)HAL_DMA_Abort(&hdma_i2c1_tx);                 /* Detiene la escritura en curso */
    (void)HAL_I2C_DeInit(&hi2c1);                       /* PE = 0 y el handle vuelve a RESET */
    __HAL_RCC_I2C1_FORCE_RESET();                       /* I2C1RST = 1: todos los registros de I2C1 a su valor de reset */
    __HAL_RCC_I2C1_RELEASE_RESET();                     /* I2C1RST = 0 */
    i2c1_bus_clear();                                   /* El esclavo suelta SDA */
    config_i2c1();                                      /* PB6/PB7 en AF4, DMA, I2C1 a 400 kHz y NVIC otra vez */

    i2c1_ocupado = 0U;                                  /* La OLED y el MPU pueden volver a usar el bus */
    bandera_mpu_dato = 0U;                              /* Un dato a medias no se guarda */
    oled_pendiente = 1U;                                /* La pantalla se redibuja enseguida */
    if ((captura_activa != 0U) || (captura_solicitada != 0U)) { /* Habia captura? */
        HAL_NVIC_DisableIRQ(EXTI0_IRQn);                /* No mas muestras */
        bandera_mpu_int = 0U;                           /* Un pulso que haya quedado no cuenta */
        if (captura_activa != 0U) {                     /* Ya se estaban guardando muestras? */
            hay_captura = 0U;                           /* Los arreglos quedaron a medias: dump no los envia */
        }                                               /* Fin de la revision */
        captura_activa = 0U;                            /* Se cancela */
        captura_solicitada = 0U;                        /* Tambien si aun no arrancaba */
        captura_anunciada = 0U;                         /* Para la siguiente */
    }                                                   /* Fin de la cancelacion */
    recuperaciones_i2c1++;                              /* Una recuperacion mas del bus (se ve con info) */
    if (i2c1_era_oled != 0U) {                          /* El bus lo tenia la OLED? */
        recuperaciones_oled++;                          /* Se le cuenta a la OLED */
    } else {                                            /* Lo tenia el MPU */
        recuperaciones_mpu++;                           /* Se le cuenta al MPU */
    }                                                   /* Fin del conteo */
}                                                       /* Fin de i2c1_recuperar */

/*
 * i2c1_bus_clear: si un esclavo quedo a mitad de un byte, sostiene SDA en bajo y el I2C1 ve
 * el bus ocupado para siempre. Con PB6 (SCL) y PB7 (SDA) como GPIO open-drain se dan hasta 9
 * pulsos en SCL (el esclavo termina su byte y suelta SDA) y despues un STOP: SDA sube con SCL
 * en alto. Es el procedimiento de la especificacion I2C de NXP (UM10204, seccion 3.1.16).
 */
static void i2c1_bus_clear(void)                        /* Libera SDA a mano */
{
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion de PB6 y PB7 */
    uint8_t pulso = 0U;                                 /* Pulsos dados */

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET); /* ODR = 1: las dos lineas sueltas */
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;                 /* PB6 = SCL, PB7 = SDA */
    gpio.Mode = GPIO_MODE_OUTPUT_OD;                    /* GPIO open-drain: el 1 lo ponen los pull-ups del modulo */
    gpio.Pull = GPIO_NOPULL;                            /* Igual que en I2C */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;                   /* El bus clear va lento */
    HAL_GPIO_Init(GPIOB, &gpio);                        /* Saca los pines de AF4 */
    espera_bus_clear();                                 /* Las lineas se asientan */

    while ((pulso < I2C1_PULSOS_CLEAR) && (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET)) { /* SDA sigue en bajo? */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); /* SCL en bajo */
        espera_bus_clear();                             /* Medio periodo */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); /* SCL en alto: el esclavo saca su siguiente bit */
        espera_bus_clear();                             /* Medio periodo */
        pulso++;                                        /* Un pulso mas */
    }                                                   /* Fin de los pulsos */

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); /* STOP: SCL en bajo */
    espera_bus_clear();                                 /* Medio periodo */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); /* SDA en bajo */
    espera_bus_clear();                                 /* Medio periodo */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); /* SCL en alto */
    espera_bus_clear();                                 /* Medio periodo */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); /* SDA sube con SCL en alto: STOP */
    espera_bus_clear();                                 /* El bus queda libre */
}                                                       /* Fin de i2c1_bus_clear (config_i2c1 devuelve los pines a AF4) */

static void espera_bus_clear(void)                      /* Espera corta sin timers */
{
    volatile uint32_t vuelta = 0U;                      /* volatile: el compilador no puede quitar el ciclo */

    for (vuelta = 0U; vuelta < I2C1_ESPERA_CLEAR; vuelta++) { /* Unos 5 us o mas */
    }                                                   /* Fin de la espera: todo el bus clear tarda menos de 1 ms */
}                                                       /* Fin de espera_bus_clear */

/*
 * config_i2c2: I2C2 maestro a 100 kHz (RM0383 seccion 18, modo estandar). PB10 = SCL en AF4 y
 * PB3 = SDA en AF9 (tabla 9 del datasheet); los dos son FT (tabla 8), por eso aguantan los
 * pull-ups a 5 V del Tiny RTC. PB3 sale del reset como JTDO, pero con SWD queda libre. Va sin
 * DMA ni interrupciones: el DS1307 se lee poco y la rubrica lo permite bloqueante.
 */
static void config_i2c2(void)                           /* Configura el bus del RTC */
{
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion de PB10 y PB3 */

    __HAL_RCC_GPIOB_CLK_ENABLE();                       /* Reloj del puerto B */
    __HAL_RCC_I2C2_CLK_ENABLE();                        /* Reloj de I2C2 (RCC_APB1ENR) */

    gpio.Pin = GPIO_PIN_10;                             /* PB10 = SCL */
    gpio.Mode = GPIO_MODE_AF_OD;                        /* Open-drain */
    gpio.Pull = GPIO_NOPULL;                            /* Pull-ups de 4.7 kohm a 5 V en el modulo */
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;                  /* Suficiente para 100 kHz */
    gpio.Alternate = GPIO_AF4_I2C2;                     /* AF4 */
    HAL_GPIO_Init(GPIOB, &gpio);                        /* Escribe los registros de PB10 */
    gpio.Pin = GPIO_PIN_3;                              /* PB3 = SDA */
    gpio.Alternate = GPIO_AF9_I2C2;                     /* AF9: en PB3 el I2C2 esta en esta columna */
    HAL_GPIO_Init(GPIOB, &gpio);                        /* Escribe los registros de PB3 */

    hi2c2.Instance = I2C2;                              /* Periferico */
    hi2c2.Init.ClockSpeed = 100000U;                    /* Modo estandar: el DS1307 no pasa de 100 kHz */
    hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;             /* No aplica en modo estandar */
    hi2c2.Init.OwnAddress1 = 0U;                        /* Es maestro */
    hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT; /* Direcciones de 7 bits */
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE; /* Sin segunda direccion */
    hi2c2.Init.OwnAddress2 = 0U;                        /* No se usa */
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE; /* Sin llamada general */
    hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;   /* Se permite estirar SCL */
    if (HAL_I2C_Init(&hi2c2) != HAL_OK) {               /* Escribe CR1, CR2, CCR y TRISE */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
}                                                       /* Fin de config_i2c2 */

/* ################################ MPU-6050 ################################ */

/*
 * config_mpu: registros del MPU-6050 (MPU-6000/6050 Register Map, por numero de registro):
 * 107 PWR_MGMT_1 = 0x01 (despierta, reloj del PLL del giroscopo X), 25 SMPLRT_DIV = 0,
 * 26 CONFIG = 0x01 (DLPF 184 Hz -> muestreo de 1 kHz), 28 ACCEL_CONFIG = 0x00 (+-2 g),
 * 55 INT_PIN_CFG = 0x10 (INT activo en alto, push-pull, pulso de 50 us, se borra al leer),
 * 56 INT_ENABLE = 0x01 (DATA_RDY_EN). Tambien PB0 con EXTI0 en flanco de subida (RM0383
 * seccion 10.2 y SYSCFG_EXTICR1); EXTI0 solo se habilita en el NVIC durante una captura.
 */
static void config_mpu(void)                            /* Configura el acelerometro */
{
    static const uint8_t registros[6][2] = {            /* Pares registro, valor en orden */
        {MPU_REG_PWR_MGMT_1, 0x01U},                    /* Sale del modo de sueno */
        {MPU_REG_SMPLRT_DIV, 0x00U},                    /* 1 kHz / (1 + 0) = 1 kHz */
        {MPU_REG_CONFIG, 0x01U},                        /* DLPF_CFG = 1 */
        {MPU_REG_ACCEL_CONFIG, 0x00U},                  /* AFS_SEL = 0: +-2 g */
        {MPU_REG_INT_PIN_CFG, 0x10U},                   /* INT_RD_CLEAR = 1 */
        {MPU_REG_INT_ENABLE, 0x01U}                     /* DATA_RDY_EN = 1 */
    };                                                  /* Fin de la tabla */
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion de PB0 */
    uint8_t valor = 0U;                                 /* Copia del valor: el HAL pide un puntero no constante */
    uint8_t i = 0U;                                     /* Recorre la tabla */

    mpu_ok = 1U;                                        /* Se supone que responde hasta que una escritura falle */
    for (i = 0U; i < 6U; i++) {                         /* Los 6 registros */
        valor = registros[i][1];                        /* Valor a escribir */
        if (HAL_I2C_Mem_Write(&hi2c1, MPU_DIRECCION, registros[i][0], I2C_MEMADD_SIZE_8BIT, &valor, 1U, I2C_TIMEOUT_MS) != HAL_OK) { /* Bloqueante: aun no hay nada mas en el bus */
            mpu_ok = 0U;                                /* No respondio */
        }                                               /* Fin de la revision */
    }                                                   /* Fin del recorrido */

    __HAL_RCC_GPIOB_CLK_ENABLE();                       /* Reloj del puerto B */
    gpio.Pin = MPU_INT_PIN;                             /* PB0 */
    gpio.Mode = GPIO_MODE_IT_RISING;                    /* Entrada con EXTI0 en flanco de subida (RTSR) */
    gpio.Pull = GPIO_PULLDOWN;                          /* Si el cable se suelta no hay pulsos falsos */
    HAL_GPIO_Init(GPIOB, &gpio);                        /* Tambien elige el puerto B en SYSCFG_EXTICR1 */
    HAL_NVIC_SetPriority(EXTI0_IRQn, 1U, 0U);           /* La mas alta: la muestra no debe esperar */
}                                                       /* Fin de config_mpu (EXTI0 queda deshabilitada en el NVIC) */

static void mpu_leer_dma(void)                          /* Lanza la lectura de los 6 bytes de aceleracion */
{
    HAL_StatusTypeDef resultado = HAL_OK;               /* Lo que devuelve el HAL */

    i2c1_era_oled = 0U;                                 /* El bus lo usa el MPU */
    i2c1_inicio_ms = HAL_GetTick();                     /* Desde aqui cuentan los 50 ms */
    i2c1_ocupado = 1U;                                  /* Antes de arrancar, por si el aviso de fin llega enseguida */
    resultado = HAL_I2C_Mem_Read_DMA(&hi2c1, MPU_DIRECCION, MPU_REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT, mpu_rx, MPU_BYTES_DATOS); /* Registros 59 a 64 */
    if ((resultado == HAL_BUSY) && (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY)) { /* Otra transferencia legitima tiene el handle? */
        if (captura_activa != 0U) {                     /* Era una muestra de la captura? */
            bandera_mpu_int = 1U;                       /* Se pide otra vez cuando el bus se libere */
        } else {                                        /* Lectura periodica */
            mpu_pendiente = 1U;                         /* Se pide otra vez cuando el bus se libere */
        }                                               /* Fin del reintento (i2c1_ocupado sigue en 1: lo baja quien tiene el bus o el limite de 50 ms) */
    } else if (resultado != HAL_OK) {                   /* HAL_ERROR, HAL_TIMEOUT o BUSY con el bus pegado */
        i2c1_ocupado = 0U;                              /* No arranco: el bus queda libre */
        i2c1_falla = 1U;                                /* Falla real: toca recuperar */
    }                                                   /* Fin del arranque */
}                                                       /* Fin de mpu_leer_dma */

static void mpu_guardar_dato(void)                      /* Arma X, Y, Z con los bytes que trajo la DMA */
{
    acc_x = (int16_t)(((uint16_t)mpu_rx[0] << 8) | mpu_rx[1]); /* Big-endian: primero el byte alto */
    acc_y = (int16_t)(((uint16_t)mpu_rx[2] << 8) | mpu_rx[3]); /* Y */
    acc_z = (int16_t)(((uint16_t)mpu_rx[4] << 8) | mpu_rx[5]); /* Z */
    if ((captura_activa != 0U) && (captura_indice < NUM_MUESTRAS)) { /* Hay captura y queda espacio? */
        captura_x[captura_indice] = acc_x;              /* Guarda X */
        captura_y[captura_indice] = acc_y;              /* Guarda Y */
        captura_z[captura_indice] = acc_z;              /* Guarda Z */
        captura_indice++;                               /* Una muestra mas */
    }                                                   /* Fin de la captura */
}                                                       /* Fin de mpu_guardar_dato */

static void formatear_g(char *destino, size_t tamano, int16_t cuentas) /* Cuentas a "+1.00" sin floats */
{
    int32_t valor = (cuentas < 0) ? -(int32_t)cuentas : (int32_t)cuentas; /* Valor absoluto */
    int32_t centesimas = ((valor * 100) + (MPU_CUENTAS_POR_G / 2)) / MPU_CUENTAS_POR_G; /* Centesimas de g, redondeadas */

    (void)snprintf(destino, tamano, "%c%ld.%02ld", (cuentas < 0) ? '-' : '+', /* Signo */
                   (long)(centesimas / 100), (long)(centesimas % 100)); /* Parte entera y decimales */
}                                                       /* Fin de formatear_g */

static void captura_iniciar(void)                       /* Arranca la captura de 512 muestras */
{
    captura_solicitada = 0U;                            /* La solicitud ya se atendio */
    captura_anunciada = 0U;                             /* Para la siguiente */
    captura_indice = 0U;                                /* Desde la primera muestra */
    muestras_perdidas = 0U;                             /* Sin perdidas aun */
    bandera_mpu_int = 0U;                               /* Sin pulsos viejos */
    captura_activa = 1U;                                /* Nadie mas usa I2C1 desde aqui */
    captura_inicio_ms = HAL_GetTick();                  /* Marca de tiempo inicial */
    __HAL_GPIO_EXTI_CLEAR_IT(MPU_INT_PIN);              /* Borra el pendiente de EXTI_PR: el MPU pulsa siempre */
    HAL_NVIC_ClearPendingIRQ(EXTI0_IRQn);               /* Y el pendiente del NVIC */
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);                     /* Desde aqui cada pulso de INT es una muestra */
}                                                       /* Fin de captura_iniciar */

static void captura_terminar(void)                      /* Cierra la captura e informa */
{
    char texto[96];                                     /* Mensaje armado */

    HAL_NVIC_DisableIRQ(EXTI0_IRQn);                    /* No mas muestras */
    bandera_mpu_int = 0U;                               /* Un pulso que haya quedado no cuenta */
    captura_activa = 0U;                                /* I2C1 queda para la OLED y el modo nivel */
    captura_duracion_ms = HAL_GetTick() - captura_inicio_ms; /* ~512 ms si el muestreo es de 1 kHz */
    hay_captura = 1U;                                   /* Ya se puede usar dump */
    oled_pendiente = 1U;                                /* Quita CAPTURANDO de la pantalla */
    (void)snprintf(texto, sizeof texto, "\r\ncaptura lista: %u muestras en %lu ms, %lu perdidas. Use dump\r\n> ", /* Resultado */
                   (unsigned)captura_indice, (unsigned long)captura_duracion_ms, (unsigned long)muestras_perdidas); /* Valores */
    uart_enviar(texto);                                 /* A la cola */
}                                                       /* Fin de captura_terminar */

static void dump_enviar_lineas(void)                    /* Escribe lineas CSV mientras quepan en la cola */
{
    char texto[DUMP_ESPACIO_MIN];                       /* Una linea (o el resumen) */

    while ((dump_indice < NUM_MUESTRAS) && (uart_espacio_libre() >= DUMP_ESPACIO_MIN)) { /* Quedan muestras y hay espacio? */
        (void)snprintf(texto, sizeof texto, "%u,%d,%d,%d\r\n", (unsigned)dump_indice, /* n */
                       (int)captura_x[dump_indice], (int)captura_y[dump_indice], (int)captura_z[dump_indice]); /* ax, ay, az en cuentas */
        uart_enviar(texto);                             /* A la cola */
        dump_indice++;                                  /* Siguiente muestra */
    }                                                   /* Fin de las lineas */
    if ((dump_indice >= NUM_MUESTRAS) && (uart_espacio_libre() >= DUMP_ESPACIO_MIN)) { /* Ya van todas y cabe el resumen? */
        (void)snprintf(texto, sizeof texto, "# %u muestras en %lu ms, %lu perdidas, 16384 = 1 g\r\n> ", /* Resumen */
                       (unsigned)NUM_MUESTRAS, (unsigned long)captura_duracion_ms, (unsigned long)muestras_perdidas); /* Valores */
        uart_enviar(texto);                             /* A la cola */
        dump_activo = 0U;                               /* Fin del dump */
    }                                                   /* Fin del resumen */
}                                                       /* Fin de dump_enviar_lineas */

/* ################################# DS1307 ################################# */

/*
 * rtc_leer: DS1307 por I2C2 (datasheet del DS1307, Timekeeper Registers). Lee de una vez los
 * registros 0x00 a 0x06: segundos (bit 7 = CH), minutos, horas (bit 6 = 12/24), dia de la
 * semana (1 a 7), dia, mes y ano, todos en BCD. Si no responde solo baja rtc_ok.
 */
static void rtc_leer(void)                              /* Lee fecha y hora */
{
    uint8_t datos[7];                                   /* Registros 0x00 a 0x06 */

    if (HAL_I2C_Mem_Read(&hi2c2, RTC_DIRECCION, RTC_REG_SEGUNDOS, I2C_MEMADD_SIZE_8BIT, datos, 7U, I2C_TIMEOUT_MS) != HAL_OK) { /* Lectura bloqueante */
        rtc_ok = 0U;                                    /* No respondio */
        return;                                         /* Se conservan los valores anteriores */
    }                                                   /* Fin de la revision */
    rtc_ok = 1U;                                        /* Respondio */
    rtc_detenido = ((datos[0] & RTC_BIT_CH) != 0U) ? 1U : 0U; /* Bit CH */
    rtc_segundo = bcd_a_binario(datos[0] & 0x7FU);      /* Sin el bit CH */
    rtc_minuto = bcd_a_binario(datos[1] & 0x7FU);       /* Bits 6..0 */
    rtc_hora = bcd_a_binario(datos[2] & 0x3FU);         /* Bits 5..0 en formato de 24 h */
    rtc_dia_semana = datos[3] & 0x07U;                  /* Bits 2..0 */
    rtc_dia = bcd_a_binario(datos[4] & 0x3FU);          /* Bits 5..0 */
    rtc_mes = bcd_a_binario(datos[5] & 0x1FU);          /* Bits 4..0 */
    rtc_anio = bcd_a_binario(datos[6]);                 /* Los 8 bits */
}                                                       /* Fin de rtc_leer */

static uint8_t rtc_escribir(uint8_t registro, uint8_t *datos, uint16_t cantidad) /* Escribe registros seguidos */
{
    rtc_ok = (HAL_I2C_Mem_Write(&hi2c2, RTC_DIRECCION, registro, I2C_MEMADD_SIZE_8BIT, datos, cantidad, I2C_TIMEOUT_MS) == HAL_OK) ? 1U : 0U; /* El puntero del DS1307 avanza solo */
    return rtc_ok;                                      /* 1 si respondio */
}                                                       /* Fin de rtc_escribir */

static uint8_t bcd_a_binario(uint8_t bcd)               /* Decenas en el nibble alto, unidades en el bajo */
{
    return (uint8_t)(((bcd >> 4) * 10U) + (bcd & 0x0FU)); /* 0x59 -> 5 x 10 + 9 = 59 */
}                                                       /* Fin de bcd_a_binario */

static uint8_t binario_a_bcd(uint8_t valor)             /* Lo contrario */
{
    return (uint8_t)(((valor / 10U) << 4) | (valor % 10U)); /* 59 -> 0x50 | 0x09 = 0x59 */
}                                                       /* Fin de binario_a_bcd */

static uint8_t dias_del_mes(uint8_t mes, uint8_t anio)  /* Dias que tiene el mes */
{
    static const uint8_t dias[12] = {31U, 28U, 31U, 30U, 31U, 30U, 31U, 31U, 30U, 31U, 30U, 31U}; /* Enero a diciembre */

    if ((mes == 2U) && ((anio % 4U) == 0U)) {           /* Febrero bisiesto? (2000 a 2099: cada 4 anos) */
        return 29U;                                     /* 29 dias */
    }                                                   /* Fin de la revision */
    return dias[mes - 1U];                              /* El resto de la tabla */
}                                                       /* Fin de dias_del_mes */

static uint8_t calcular_dia_semana(uint8_t dia, uint8_t mes, uint8_t anio) /* Metodo de Sakamoto */
{
    static const uint8_t ajuste[12] = {0U, 3U, 2U, 5U, 0U, 3U, 5U, 1U, 4U, 6U, 2U, 4U}; /* Desfase de cada mes */
    uint32_t a = 2000U + anio;                          /* Ano completo */
    uint32_t resultado = 0U;                            /* 0 = domingo ... 6 = sabado */

    if (mes < 3U) {                                     /* Enero y febrero cuentan como del ano anterior */
        a--;                                            /* Asi el dia bisiesto queda al final */
    }                                                   /* Fin del ajuste */
    resultado = (a + (a / 4U) - (a / 100U) + (a / 400U) + ajuste[mes - 1U] + dia) % 7U; /* Formula */
    return (resultado == 0U) ? 7U : (uint8_t)resultado; /* DS1307: 1 = lunes ... 7 = domingo */
}                                                       /* Fin de calcular_dia_semana */

/* ################################## OLED ################################## */

static const uint8_t fuente_5x7[95][FUENTE_ANCHO] = {   /* ASCII 32 a 126; cada byte es una columna, bit 0 arriba */
    {0x00, 0x00, 0x00, 0x00, 0x00},                     /* 0x20 ' ' */
    {0x00, 0x00, 0x5F, 0x00, 0x00},                     /* 0x21 '!' */
    {0x00, 0x07, 0x00, 0x07, 0x00},                     /* 0x22 '"' */
    {0x14, 0x7F, 0x14, 0x7F, 0x14},                     /* 0x23 '#' */
    {0x24, 0x2A, 0x7F, 0x2A, 0x12},                     /* 0x24 '$' */
    {0x23, 0x13, 0x08, 0x64, 0x62},                     /* 0x25 '%' */
    {0x36, 0x49, 0x55, 0x22, 0x50},                     /* 0x26 '&' */
    {0x00, 0x05, 0x03, 0x00, 0x00},                     /* 0x27 comilla simple */
    {0x00, 0x1C, 0x22, 0x41, 0x00},                     /* 0x28 '(' */
    {0x00, 0x41, 0x22, 0x1C, 0x00},                     /* 0x29 ')' */
    {0x14, 0x08, 0x3E, 0x08, 0x14},                     /* 0x2A asterisco */
    {0x08, 0x08, 0x3E, 0x08, 0x08},                     /* 0x2B '+' */
    {0x00, 0x50, 0x30, 0x00, 0x00},                     /* 0x2C ',' */
    {0x08, 0x08, 0x08, 0x08, 0x08},                     /* 0x2D '-' */
    {0x00, 0x60, 0x60, 0x00, 0x00},                     /* 0x2E '.' */
    {0x20, 0x10, 0x08, 0x04, 0x02},                     /* 0x2F barra */
    {0x3E, 0x51, 0x49, 0x45, 0x3E},                     /* 0x30 '0' */
    {0x00, 0x42, 0x7F, 0x40, 0x00},                     /* 0x31 '1' */
    {0x42, 0x61, 0x51, 0x49, 0x46},                     /* 0x32 '2' */
    {0x21, 0x41, 0x45, 0x4B, 0x31},                     /* 0x33 '3' */
    {0x18, 0x14, 0x12, 0x7F, 0x10},                     /* 0x34 '4' */
    {0x27, 0x45, 0x45, 0x45, 0x39},                     /* 0x35 '5' */
    {0x3C, 0x4A, 0x49, 0x49, 0x30},                     /* 0x36 '6' */
    {0x01, 0x71, 0x09, 0x05, 0x03},                     /* 0x37 '7' */
    {0x36, 0x49, 0x49, 0x49, 0x36},                     /* 0x38 '8' */
    {0x06, 0x49, 0x49, 0x29, 0x1E},                     /* 0x39 '9' */
    {0x00, 0x36, 0x36, 0x00, 0x00},                     /* 0x3A ':' */
    {0x00, 0x56, 0x36, 0x00, 0x00},                     /* 0x3B ';' */
    {0x08, 0x14, 0x22, 0x41, 0x00},                     /* 0x3C '<' */
    {0x14, 0x14, 0x14, 0x14, 0x14},                     /* 0x3D '=' */
    {0x00, 0x41, 0x22, 0x14, 0x08},                     /* 0x3E '>' */
    {0x02, 0x01, 0x51, 0x09, 0x06},                     /* 0x3F '?' */
    {0x32, 0x49, 0x79, 0x41, 0x3E},                     /* 0x40 '@' */
    {0x7E, 0x11, 0x11, 0x11, 0x7E},                     /* 0x41 'A' */
    {0x7F, 0x49, 0x49, 0x49, 0x36},                     /* 0x42 'B' */
    {0x3E, 0x41, 0x41, 0x41, 0x22},                     /* 0x43 'C' */
    {0x7F, 0x41, 0x41, 0x22, 0x1C},                     /* 0x44 'D' */
    {0x7F, 0x49, 0x49, 0x49, 0x41},                     /* 0x45 'E' */
    {0x7F, 0x09, 0x09, 0x09, 0x01},                     /* 0x46 'F' */
    {0x3E, 0x41, 0x49, 0x49, 0x7A},                     /* 0x47 'G' */
    {0x7F, 0x08, 0x08, 0x08, 0x7F},                     /* 0x48 'H' */
    {0x00, 0x41, 0x7F, 0x41, 0x00},                     /* 0x49 'I' */
    {0x20, 0x40, 0x41, 0x3F, 0x01},                     /* 0x4A 'J' */
    {0x7F, 0x08, 0x14, 0x22, 0x41},                     /* 0x4B 'K' */
    {0x7F, 0x40, 0x40, 0x40, 0x40},                     /* 0x4C 'L' */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F},                     /* 0x4D 'M' */
    {0x7F, 0x04, 0x08, 0x10, 0x7F},                     /* 0x4E 'N' */
    {0x3E, 0x41, 0x41, 0x41, 0x3E},                     /* 0x4F 'O' */
    {0x7F, 0x09, 0x09, 0x09, 0x06},                     /* 0x50 'P' */
    {0x3E, 0x41, 0x51, 0x21, 0x5E},                     /* 0x51 'Q' */
    {0x7F, 0x09, 0x19, 0x29, 0x46},                     /* 0x52 'R' */
    {0x46, 0x49, 0x49, 0x49, 0x31},                     /* 0x53 'S' */
    {0x01, 0x01, 0x7F, 0x01, 0x01},                     /* 0x54 'T' */
    {0x3F, 0x40, 0x40, 0x40, 0x3F},                     /* 0x55 'U' */
    {0x1F, 0x20, 0x40, 0x20, 0x1F},                     /* 0x56 'V' */
    {0x3F, 0x40, 0x38, 0x40, 0x3F},                     /* 0x57 'W' */
    {0x63, 0x14, 0x08, 0x14, 0x63},                     /* 0x58 'X' */
    {0x07, 0x08, 0x70, 0x08, 0x07},                     /* 0x59 'Y' */
    {0x61, 0x51, 0x49, 0x45, 0x43},                     /* 0x5A 'Z' */
    {0x00, 0x7F, 0x41, 0x41, 0x00},                     /* 0x5B '[' */
    {0x02, 0x04, 0x08, 0x10, 0x20},                     /* 0x5C barra invertida */
    {0x00, 0x41, 0x41, 0x7F, 0x00},                     /* 0x5D ']' */
    {0x04, 0x02, 0x01, 0x02, 0x04},                     /* 0x5E '^' */
    {0x40, 0x40, 0x40, 0x40, 0x40},                     /* 0x5F '_' */
    {0x00, 0x01, 0x02, 0x04, 0x00},                     /* 0x60 '`' */
    {0x20, 0x54, 0x54, 0x54, 0x78},                     /* 0x61 'a' */
    {0x7F, 0x48, 0x44, 0x44, 0x38},                     /* 0x62 'b' */
    {0x38, 0x44, 0x44, 0x44, 0x20},                     /* 0x63 'c' */
    {0x38, 0x44, 0x44, 0x48, 0x7F},                     /* 0x64 'd' */
    {0x38, 0x54, 0x54, 0x54, 0x18},                     /* 0x65 'e' */
    {0x08, 0x7E, 0x09, 0x01, 0x02},                     /* 0x66 'f' */
    {0x0C, 0x52, 0x52, 0x52, 0x3E},                     /* 0x67 'g' */
    {0x7F, 0x08, 0x04, 0x04, 0x78},                     /* 0x68 'h' */
    {0x00, 0x44, 0x7D, 0x40, 0x00},                     /* 0x69 'i' */
    {0x20, 0x40, 0x44, 0x3D, 0x00},                     /* 0x6A 'j' */
    {0x7F, 0x10, 0x28, 0x44, 0x00},                     /* 0x6B 'k' */
    {0x00, 0x41, 0x7F, 0x40, 0x00},                     /* 0x6C 'l' */
    {0x7C, 0x04, 0x18, 0x04, 0x78},                     /* 0x6D 'm' */
    {0x7C, 0x08, 0x04, 0x04, 0x78},                     /* 0x6E 'n' */
    {0x38, 0x44, 0x44, 0x44, 0x38},                     /* 0x6F 'o' */
    {0x7C, 0x14, 0x14, 0x14, 0x08},                     /* 0x70 'p' */
    {0x08, 0x14, 0x14, 0x18, 0x7C},                     /* 0x71 'q' */
    {0x7C, 0x08, 0x04, 0x04, 0x08},                     /* 0x72 'r' */
    {0x48, 0x54, 0x54, 0x54, 0x20},                     /* 0x73 's' */
    {0x04, 0x3F, 0x44, 0x40, 0x20},                     /* 0x74 't' */
    {0x3C, 0x40, 0x40, 0x20, 0x7C},                     /* 0x75 'u' */
    {0x1C, 0x20, 0x40, 0x20, 0x1C},                     /* 0x76 'v' */
    {0x3C, 0x40, 0x30, 0x40, 0x3C},                     /* 0x77 'w' */
    {0x44, 0x28, 0x10, 0x28, 0x44},                     /* 0x78 'x' */
    {0x0C, 0x50, 0x50, 0x50, 0x3C},                     /* 0x79 'y' */
    {0x44, 0x64, 0x54, 0x4C, 0x44},                     /* 0x7A 'z' */
    {0x00, 0x08, 0x36, 0x41, 0x00},                     /* 0x7B '{' */
    {0x00, 0x00, 0x7F, 0x00, 0x00},                     /* 0x7C '|' */
    {0x00, 0x41, 0x36, 0x08, 0x00},                     /* 0x7D '}' */
    {0x10, 0x08, 0x08, 0x10, 0x08}                      /* 0x7E '~' */
};                                                      /* Fin de la fuente */

/*
 * config_oled: SSD1306 128x64 por I2C1 (datasheet del SSD1306, seccion 9 Command Table, y la
 * nota de la bomba de carga 8Dh). Cada envio empieza con un byte de control: 0x00 = comandos,
 * 0x40 = datos. Se envia bloqueante porque al arrancar nadie mas usa el bus.
 */
static void config_oled(void)                           /* Arranca la pantalla */
{
    static uint8_t comandos[] = {                       /* Secuencia de arranque */
        0xAE,                                           /* Pantalla apagada mientras se configura */
        0xD5, 0x80,                                     /* Divisor y frecuencia del oscilador interno (valor de reset) */
        0xA8, 0x3F,                                     /* Multiplex de 64 filas */
        0xD3, 0x00,                                     /* Sin desplazamiento vertical */
        0x40,                                           /* La RAM empieza en la fila 0 */
        0x8D, 0x14,                                     /* Bomba de carga encendida: el modulo no trae fuente de 7 V */
        0x20, 0x00,                                     /* Direccionamiento horizontal: el puntero pasa sola a la siguiente pagina */
        0xA1,                                           /* Columna 127 en SEG0: la imagen no sale espejada */
        0xC8,                                           /* COM de abajo hacia arriba: la imagen no sale al reves */
        0xDA, 0x12,                                     /* Configuracion de pines COM para 128x64 */
        0x81, 0xCF,                                     /* Contraste */
        0xD9, 0xF1,                                     /* Precarga con la bomba interna */
        0xDB, 0x40,                                     /* Nivel de VCOMH */
        0xA4,                                           /* La pantalla muestra la RAM */
        0xA6,                                           /* Normal: 1 = pixel encendido */
        0xAF                                            /* Pantalla encendida */
    };                                                  /* Fin de la secuencia */

    oled_ok = (HAL_I2C_Mem_Write(&hi2c1, OLED_DIRECCION, OLED_CONTROL_CMD, I2C_MEMADD_SIZE_8BIT, comandos, sizeof comandos, I2C_TIMEOUT_MS) == HAL_OK) ? 1U : 0U; /* 1 si respondio */
}                                                       /* Fin de config_oled */

static void oled_escribir_linea(uint8_t linea_oled, const char *texto) /* Copia un texto a una pagina del framebuffer */
{
    uint16_t inicio = (uint16_t)(linea_oled * OLED_ANCHO); /* Primer byte de la pagina */
    uint8_t c = 0U;                                     /* Caracter actual */
    uint8_t col = 0U;                                   /* Columna dentro del caracter */
    uint8_t caracter = 0U;                              /* Codigo ASCII */

    for (c = 0U; (texto[c] != '\0') && (c < OLED_COLUMNAS_TEXTO); c++) { /* Hasta 21 caracteres */
        caracter = (uint8_t)texto[c];                   /* Codigo del caracter */
        if ((caracter < 32U) || (caracter > 126U)) {    /* Fuera de la fuente? */
            caracter = '?';                             /* Se muestra un signo de pregunta */
        }                                               /* Fin de la revision */
        for (col = 0U; col < FUENTE_ANCHO; col++) {     /* Las 5 columnas */
            oled_buffer[inicio + (c * FUENTE_PASO) + col] = fuente_5x7[caracter - 32U][col]; /* La sexta queda en 0: espacio */
        }                                               /* Fin de las columnas */
    }                                                   /* Fin de los caracteres */
}                                                       /* Fin de oled_escribir_linea */

static void oled_dibujar_pantalla(void)                 /* Arma la pantalla completa en el framebuffer */
{
    char texto[32];                                     /* Una linea; lo que pase de 21 caracteres no se dibuja */
    char g[8];                                          /* Un eje en g */

    memset(oled_buffer, 0, sizeof oled_buffer);         /* Pantalla en negro */
    if (rtc_ok != 0U) {                                 /* El RTC respondio? */
        (void)snprintf(texto, sizeof texto, "%02u/%02u/20%02u  %02u:%02u:%02u", /* Linea 0: fecha y hora */
                       (unsigned)rtc_dia, (unsigned)rtc_mes, (unsigned)rtc_anio, /* Fecha */
                       (unsigned)rtc_hora, (unsigned)rtc_minuto, (unsigned)rtc_segundo); /* Hora */
        oled_escribir_linea(0U, texto);                 /* Al framebuffer */
    } else {                                            /* No respondio */
        oled_escribir_linea(0U, "RTC no responde");     /* Se avisa en pantalla */
    }                                                   /* Fin de la linea 0 */
    if ((captura_solicitada != 0U) || (captura_activa != 0U)) { /* Hay captura? */
        oled_escribir_linea(1U, "*** CAPTURANDO ***");  /* Linea 1 */
    }                                                   /* Fin de la linea 1 */
    if (mpu_ok != 0U) {                                 /* El MPU respondio? */
        formatear_g(g, sizeof g, acc_x);                /* X */
        (void)snprintf(texto, sizeof texto, "ACC X: %s g", g); /* Linea 2 */
        oled_escribir_linea(2U, texto);                 /* Al framebuffer */
        formatear_g(g, sizeof g, acc_y);                /* Y */
        (void)snprintf(texto, sizeof texto, "    Y: %s g", g); /* Linea 3 */
        oled_escribir_linea(3U, texto);                 /* Al framebuffer */
        formatear_g(g, sizeof g, acc_z);                /* Z */
        (void)snprintf(texto, sizeof texto, "    Z: %s g", g); /* Linea 4 */
        oled_escribir_linea(4U, texto);                 /* Al framebuffer */
    } else {                                            /* No respondio */
        oled_escribir_linea(2U, "MPU no responde");     /* Se avisa en pantalla */
    }                                                   /* Fin de las lineas 2 a 4 */
    oled_escribir_linea(5U, (modo_cinta == MODO_NIVEL) ? "CINTA: NIVEL" : "CINTA: MANUAL"); /* Linea 5 */
    (void)snprintf(texto, sizeof texto, "COLOR %u %u %u", /* Linea 6 */
                   (unsigned)color_actual[0], (unsigned)color_actual[1], (unsigned)color_actual[2]); /* R G B */
    oled_escribir_linea(6U, texto);                     /* Al framebuffer */
    (void)snprintf(texto, sizeof texto, "BRILLO %u %%", (unsigned)brillo); /* Linea 7 */
    oled_escribir_linea(7U, texto);                     /* Al framebuffer */
}                                                       /* Fin de oled_dibujar_pantalla */

static void oled_enviar_cuadro(void)                    /* Envia el framebuffer completo */
{
    static uint8_t ventana[] = {0x21, 0x00, 0x7F, 0x22, 0x00, 0x07}; /* Columnas 0 a 127, paginas 0 a 7 */
    HAL_StatusTypeDef resultado = HAL_OK;               /* Lo que devuelve el HAL */

    i2c1_era_oled = 1U;                                 /* El bus lo usa la OLED */
    i2c1_inicio_ms = HAL_GetTick();                     /* Desde aqui cuentan los 50 ms */
    i2c1_ocupado = 1U;                                  /* Antes de arrancar, por si el aviso de fin llega enseguida */
    resultado = HAL_I2C_Mem_Write(&hi2c1, OLED_DIRECCION, OLED_CONTROL_CMD, I2C_MEMADD_SIZE_8BIT, ventana, sizeof ventana, I2C_TIMEOUT_MS); /* El puntero vuelve a la esquina */
    if (resultado == HAL_OK) {                          /* La ventana llego? */
        resultado = HAL_I2C_Mem_Write_DMA(&hi2c1, OLED_DIRECCION, OLED_CONTROL_DATOS, I2C_MEMADD_SIZE_8BIT, oled_buffer, OLED_BYTES); /* 1024 bytes por DMA */
    }                                                   /* Fin de los dos pasos */
    if ((resultado == HAL_BUSY) && (HAL_I2C_GetState(&hi2c1) != HAL_I2C_STATE_READY)) { /* Otra transferencia legitima tiene el handle? */
        oled_pendiente = 1U;                            /* Se redibuja cuando el bus se libere (i2c1_ocupado sigue en 1) */
    } else if (resultado != HAL_OK) {                   /* HAL_ERROR, HAL_TIMEOUT o BUSY con el bus pegado */
        i2c1_ocupado = 0U;                              /* No arranco: el bus queda libre */
        i2c1_falla = 1U;                                /* Falla real: toca recuperar */
    }                                                   /* Fin del arranque */
}                                                       /* Fin de oled_enviar_cuadro */

/* ############################## CINTA WS2812 ############################## */

/*
 * config_cinta: SPI1 maestro solo para transmitir (RM0383 seccion 20, SPI_CR1: MSTR, BR = 011
 * -> /16, CPOL = 0, CPHA = 0, DFF = 0, LSBFIRST = 0, SSM = 1, SSI = 1). Esta en APB2:
 * 100 MHz / 16 = 6.25 MHz. Solo se saca MOSI en PB5 (AF5, tabla 9 del datasheet) en
 * open-drain, con el pull-up externo a 5 V. DMA2 Stream3 Canal 3 = SPI1_TX (RM0383 tabla 28).
 * Tiempos del WS2812B segun su datasheet: T0H 0.4 us, T1H 0.8 us, T0L 0.85 us, T1L 0.45 us
 * (+-150 ns) y reset de mas de 280 us.
 */
static void config_cinta(void)                          /* Configura SPI1 y su DMA */
{
    GPIO_InitTypeDef gpio = {0};                        /* Configuracion de PB5 */

    __HAL_RCC_GPIOB_CLK_ENABLE();                       /* Reloj del puerto B */
    __HAL_RCC_SPI1_CLK_ENABLE();                        /* Reloj de SPI1 (RCC_APB2ENR) */
    __HAL_RCC_DMA2_CLK_ENABLE();                        /* Reloj de DMA2 */

    gpio.Pin = GPIO_PIN_5;                              /* PB5 = SPI1_MOSI */
    gpio.Mode = GPIO_MODE_AF_OD;                        /* Open-drain: el 1 lo pone el pull-up de 5 V */
    gpio.Pull = GPIO_NOPULL;                            /* El pull-up es externo */
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;                  /* Flanco de bajada rapido a 6.25 MHz */
    gpio.Alternate = GPIO_AF5_SPI1;                     /* AF5 */
    HAL_GPIO_Init(GPIOB, &gpio);                        /* Escribe los registros de PB5 */

    hdma_spi1_tx.Instance = DMA2_Stream3;               /* Stream 3 de DMA2 */
    hdma_spi1_tx.Init.Channel = DMA_CHANNEL_3;          /* CHSEL = 3: SPI1_TX */
    hdma_spi1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH; /* De la RAM al DR */
    hdma_spi1_tx.Init.PeriphInc = DMA_PINC_DISABLE;     /* Siempre el mismo DR */
    hdma_spi1_tx.Init.MemInc = DMA_MINC_ENABLE;         /* Recorre el buffer */
    hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE; /* Bytes */
    hdma_spi1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE; /* Bytes */
    hdma_spi1_tx.Init.Mode = DMA_NORMAL;                /* Un envio por llamada */
    hdma_spi1_tx.Init.Priority = DMA_PRIORITY_MEDIUM;   /* Sin huecos entre bytes a 6.25 MHz */
    hdma_spi1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;  /* Modo directo */
    if (HAL_DMA_Init(&hdma_spi1_tx) != HAL_OK) {        /* Escribe DMA_SxCR */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */
    __HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx);        /* SPI1 y su DMA se apuntan entre si */

    hspi1.Instance = SPI1;                              /* Periferico */
    hspi1.Init.Mode = SPI_MODE_MASTER;                  /* MSTR = 1 y SSI = 1 */
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;        /* Full duplex, pero solo se saca MOSI */
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;            /* DFF = 0: un bit WS2812B por byte */
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;          /* CPOL = 0 */
    hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;              /* CPHA = 0 */
    hspi1.Init.NSS = SPI_NSS_SOFT;                      /* SSM = 1: sin pin NSS */
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; /* 100 MHz / 16 = 6.25 MHz: 160 ns por bit */
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;             /* El 1 de 0xC0/0xF8 sale primero */
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;             /* Formato Motorola */
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE; /* Sin CRC */
    hspi1.Init.CRCPolynomial = 10U;                     /* No se usa, pero el HAL lo valida */
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {               /* Escribe SPI_CR1 y SPI_CR2 */
        error_fatal();                                  /* No deberia fallar */
    }                                                   /* Fin de la revision */

    HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 2U, 0U);    /* Fin del envio */
    HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);              /* Habilita el stream en el NVIC */
}                                                       /* Fin de config_cinta */

static void cinta_llenar(uint8_t rojo, uint8_t verde, uint8_t azul) /* Todos los LEDs del mismo color */
{
    uint8_t i = 0U;                                     /* Recorre los LEDs */

    for (i = 0U; i < CINTA_NUM_LEDS; i++) {             /* Los 4 LEDs */
        cinta_rgb[i][0] = rojo;                         /* Rojo */
        cinta_rgb[i][1] = verde;                        /* Verde */
        cinta_rgb[i][2] = azul;                         /* Azul */
    }                                                   /* Fin del recorrido */
    color_actual[0] = rojo;                             /* Lo que muestra la OLED */
    color_actual[1] = verde;                            /* Verde */
    color_actual[2] = azul;                             /* Azul */
    cinta_pendiente = 1U;                               /* Hay que enviar */
}                                                       /* Fin de cinta_llenar */

static void cinta_codificar(void)                       /* Convierte los colores en bytes SPI */
{
    uint16_t pos = CINTA_CEROS_INICIO;                  /* Los primeros bytes quedan en cero */
    uint8_t i = 0U;                                     /* LED actual */
    uint8_t c = 0U;                                     /* Color actual dentro del LED */
    uint8_t bit = 0U;                                   /* Bit actual dentro del color */
    uint8_t grb[3];                                     /* El WS2812B recibe verde, rojo, azul */

    for (i = 0U; i < CINTA_NUM_LEDS; i++) {             /* Los 4 LEDs */
        grb[0] = (uint8_t)(((uint16_t)cinta_rgb[i][1] * brillo) / 100U); /* Verde con el brillo */
        grb[1] = (uint8_t)(((uint16_t)cinta_rgb[i][0] * brillo) / 100U); /* Rojo con el brillo */
        grb[2] = (uint8_t)(((uint16_t)cinta_rgb[i][2] * brillo) / 100U); /* Azul con el brillo */
        for (c = 0U; c < 3U; c++) {                     /* G, R, B */
            for (bit = 0U; bit < 8U; bit++) {           /* MSB primero */
                cinta_buffer[pos] = ((grb[c] & (0x80U >> bit)) != 0U) ? CINTA_BIT_1 : CINTA_BIT_0; /* Un byte SPI por bit */
                pos++;                                  /* Siguiente byte */
            }                                           /* Fin de los bits */
        }                                               /* Fin de los colores */
    }                                                   /* Fin de los LEDs (los 240 bytes finales siguen en cero) */
}                                                       /* Fin de cinta_codificar */

static void cinta_enviar(void)                          /* Lanza el envio a la cinta */
{
    cinta_codificar();                                  /* El buffer solo se toca con el SPI libre */
    cinta_ocupada = 1U;                                 /* Antes de arrancar, por si el aviso de fin llega enseguida */
    if (HAL_SPI_Transmit_DMA(&hspi1, cinta_buffer, CINTA_BUFFER) != HAL_OK) { /* 576 bytes, ~0.74 ms */
        cinta_ocupada = 0U;                             /* No arranco: el SPI queda libre */
    }                                                   /* Fin del arranque */
}                                                       /* Fin de cinta_enviar */

static void nivel_actualizar(void)                      /* Barra de LEDs segun la inclinacion */
{
    int32_t x = NIVEL_SIGNO_X * (int32_t)acc_x;         /* Positivo = inclinado a la derecha */
    int32_t y = NIVEL_SIGNO_Y * (int32_t)acc_y;         /* Adelante o atras */
    int32_t abs_x = (x < 0) ? -x : x;                   /* |X| */
    int32_t abs_y = (y < 0) ? -y : y;                   /* |Y| */
    int32_t magnitud = 0;                               /* |aceleracion| del eje que manda */
    uint8_t color[3] = {0U, 0U, 0U};                    /* Color de la barra */
    uint8_t encendidos = 0U;                            /* LEDs de la barra */
    uint8_t i = 0U;                                     /* Recorre los LEDs */

    if (abs_x >= abs_y) {                               /* Manda el eje X? */
        magnitud = abs_x;                               /* Su magnitud */
        color[(x > 0) ? 1U : 0U] = 255U;                /* Derecha = verde, izquierda = rojo */
    } else {                                            /* Manda el eje Y */
        magnitud = abs_y;                               /* Su magnitud */
        color[2] = 255U;                                /* Adelante o atras = azul */
    }                                                   /* Fin de la eleccion del eje */
    if ((magnitud / NIVEL_PASO) > (int32_t)CINTA_NUM_LEDS) { /* Mas de 0.4 g? */
        encendidos = CINTA_NUM_LEDS;                    /* La barra llega a los 4 LEDs */
    } else {                                            /* Hasta 0.4 g */
        encendidos = (uint8_t)(magnitud / NIVEL_PASO);  /* 1 LED por cada 0.1 g; menos de 0.1 g = 0 */
    }                                                   /* Fin del calculo de la barra */
    for (i = 0U; i < CINTA_NUM_LEDS; i++) {             /* Los 4 LEDs */
        cinta_rgb[i][0] = (i < encendidos) ? color[0] : 0U; /* Rojo */
        cinta_rgb[i][1] = (i < encendidos) ? color[1] : 0U; /* Verde */
        cinta_rgb[i][2] = (i < encendidos) ? color[2] : 0U; /* Azul */
    }                                                   /* Fin del recorrido */
    color_actual[0] = (encendidos > 0U) ? color[0] : 0U; /* Lo que muestra la OLED */
    color_actual[1] = (encendidos > 0U) ? color[1] : 0U; /* Verde */
    color_actual[2] = (encendidos > 0U) ? color[2] : 0U; /* Azul */
    cinta_pendiente = 1U;                               /* Hay que enviar */
}                                                       /* Fin de nivel_actualizar */

/* ############################### CALLBACKS ################################ */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) /* Fin de periodo de un timer */
{
    if (htim->Instance == TIM10) {                      /* Fue TIM10? */
        HAL_GPIO_TogglePin(LED_ESTADO_PUERTO, LED_ESTADO_PIN); /* Invierte PC13: sigue aunque el main se trabe */
    } else if (htim->Instance == TIM11) {               /* Fue TIM11? */
        bandera_tick = 1U;                              /* Avisa que pasaron 50 ms */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)          /* Flanco en una linea EXTI */
{
    if (GPIO_Pin == MPU_INT_PIN) {                      /* Fue el INT del MPU? */
        if (bandera_mpu_int != 0U) {                    /* La muestra anterior aun no se leia? */
            muestras_perdidas++;                        /* Esa se pierde */
        }                                               /* Fin de la revision */
        bandera_mpu_int = 1U;                           /* Avisa que hay una muestra nueva */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) /* Fin de una lectura por DMA */
{
    if (hi2c->Instance == I2C1) {                       /* Fue I2C1? */
        i2c1_ocupado = 0U;                              /* El bus queda libre */
        bandera_mpu_dato = 1U;                          /* Avisa que llegaron los 6 bytes */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c) /* Fin de una escritura por DMA */
{
    if (hi2c->Instance == I2C1) {                       /* Fue I2C1? */
        i2c1_ocupado = 0U;                              /* El cuadro de la OLED termino */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)     /* Error en una transferencia por DMA */
{
    if (hi2c->Instance == I2C1) {                       /* Fue I2C1? */
        i2c1_falla = 1U;                                /* La FSM recupera el bus (abort, bus clear y reconfiguracion) */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)    /* Fin del envio por SPI */
{
    if (hspi->Instance == SPI1) {                       /* Fue SPI1? */
        cinta_ocupada = 0U;                             /* La cinta queda libre */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) /* Bloque lleno o linea en silencio */
{
    if ((huart->Instance == USART2) && (HAL_UARTEx_GetRxEventType(huart) != HAL_UART_RXEVENT_HT)) { /* USART2 y no es media transferencia? */
        uart_bloque_recibido(Size);                     /* Entrega el bloque y sigue en el otro */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) /* Salio el ultimo bit */
{
    if (huart->Instance == USART2) {                    /* Fue la USART2? */
        tx_ocupado = 0U;                                /* La DMA de TX queda libre */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)  /* Error de ruido, trama o desborde */
{
    if (huart->Instance == USART2) {                    /* Fue la USART2? */
        if (huart->gState == HAL_UART_STATE_READY) {    /* El error corto un envio? */
            tx_ocupado = 0U;                            /* Sin esto la transmision quedaria trabada */
        }                                               /* Fin de la revision del envio */
        recuperaciones_uart++;                          /* Se ve con info */
        if (rx_pausada == 0U) {                         /* La recepcion no estaba pausada a proposito? */
            uart_iniciar_rx();                          /* Con DMA un error deja la recepcion detenida */
        }                                               /* Fin de la revision de la recepcion */
    }                                                   /* Fin de la revision */
}                                                       /* Fin del callback */
