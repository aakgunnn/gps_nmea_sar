/*
 * =====================================================================================
 *
 *       Filename:  main.c
 *
 *    Description:  GPS NMEA parser using lwgps library
 *                  Live expression monitoring: watch 'gps' struct in debugger
 *
 * =====================================================================================
 */
#include <string.h>
#include "lwgps.h"
#include "xparameters.h"
#include "xuartps.h"


uint8_t count;
/* ---- GPS handle (global for live expression monitoring) ---- */
lwgps_t gps;

/* ---- Test flags (live expression ile izle) ---- */
volatile uint8_t time_received = 0;
volatile uint8_t gga_disabled = 0;

/* ---- UART ---- */
#define GPS_UART_DEVICE_ID  XPAR_XUARTPS_0_DEVICE_ID
static XUartPs uart_inst;

/* ---- GPS modulune NMEA komutu gonder (checksum otomatik) ----
 * Kullanim: gps_send_nmea("PAIR062,0,0");
 * Otomatik olarak $, *, checksum, \r\n ekler
 */
static void gps_send_nmea(const char *payload)
{
    uint8_t crc = 0;
    const char *p = payload;
    char hex_chars[] = "0123456789ABCDEF";

    /* Checksum hesapla: payload'in tum byte'larini XOR et */
    while (*p)
        crc ^= *p++;

    /* $payload*XX\r\n formatinda gonder */
    XUartPs_SendByte(uart_inst.Config.BaseAddress, '$');
    p = payload;
    while (*p)
        XUartPs_SendByte(uart_inst.Config.BaseAddress, *p++);
    XUartPs_SendByte(uart_inst.Config.BaseAddress, '*');

    /* Checksum'u 2 hex karakter olarak gonder */
    XUartPs_SendByte(uart_inst.Config.BaseAddress, hex_chars[(crc >> 4) & 0x0F]);
    XUartPs_SendByte(uart_inst.Config.BaseAddress, hex_chars[crc & 0x0F]);
    XUartPs_SendByte(uart_inst.Config.BaseAddress, '\r');
    XUartPs_SendByte(uart_inst.Config.BaseAddress, '\n');
}

/* ---- Basit gecikme ---- */
static void delay_ms(int ms)
{
    volatile int i;
    for (; ms > 0; ms--)
        for (i = 0; i < 10000; i++);
}

/* ---- UART byte oku ve parse et ---- */
static void gps_poll(void)
{
    uint8_t rx_byte;
    if (XUartPs_IsReceiveData(uart_inst.Config.BaseAddress)) {
        rx_byte = XUartPs_ReadReg(uart_inst.Config.BaseAddress, XUARTPS_FIFO_OFFSET);
        lwgps_process(&gps, &rx_byte, 1);
    }
}

static int uart_init(void)
{
    XUartPs_Config *cfg;
    int status;

    cfg = XUartPs_LookupConfig(GPS_UART_DEVICE_ID);
    if (cfg == NULL)
        return -1;

    status = XUartPs_CfgInitialize(&uart_inst, cfg, cfg->BaseAddress);
    if (status != XST_SUCCESS)
        return -1;

    XUartPs_SetBaudRate(&uart_inst, 115200);

    return 0;
}

int main(void)
{
    if (uart_init() != 0)
        return -1;

    lwgps_init(&gps);

    /* ====== Tum NMEA cumlelerini kapat (PAIR062) ======
     * gps_send_nmea() checksum'u otomatik hesaplar
     * Sadece payload'i yaz: "PAIR062,<type>,<rate>"
     */
    delay_ms(500);
    gps_send_nmea("PAIR062,0,1");  /* GGA   */
    delay_ms(200);
    gps_send_nmea("PAIR062,1,1");  /* GLL   */
    delay_ms(200);
    gps_send_nmea("PAIR062,2,1");  /* GSA   */
    delay_ms(200);
    gps_send_nmea("PAIR062,3,1");  /* GSV   */
    delay_ms(200);
    gps_send_nmea("PAIR062,4,1");  /* RMC   */
    delay_ms(200);
    gps_send_nmea("PAIR062,5,1");  /* VTG   */
    delay_ms(200);
    gps_send_nmea("PAIR062,6,1");  /* ZDA   */
    delay_ms(200);
    gps_send_nmea("PAIR062,7,1");  /* GRS   */
    delay_ms(200);
    gps_send_nmea("PAIR062,8,1");  /* GST  */
    delay_ms(200);
    gps_send_nmea("PAIR062,9,1");  /* GNS   */
    delay_ms(200);
    gga_disabled = 1;

    /* ====== Ana dongu ====== */
    while (1) {
        gps_poll();
        count++;
    }

    return 0;
}
