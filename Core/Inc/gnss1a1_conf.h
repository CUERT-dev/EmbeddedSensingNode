#define USE_I2C                         0U
#define USE_GNSS1A1_GNSS_TESEO_LIV3F   1U

#define GNSS1A1_GNSS_UART_INIT \
        GNSS_Port_UART_Init

#define GNSS1A1_GNSS_UART_DEINIT \
        GNSS_Port_UART_DeInit

#define GNSS1A1_GNSS_UART_TRANSMIT_IT \
        GNSS1A1_GNSS_UART_Transmit_IT

#define GNSS1A1_GNSS_UART_RECEIVE_IT \
        GNSS1A1_GNSS_UART_Receive_IT

#define GNSS1A1_GNSS_UART_CLEAR_OREF \
        GNSS1A1_GNSS_UART_ClearOREF

#define GNSS1A1_GNSS_GET_TICK \
        GNSS1A1_GNSS_GetTick
        