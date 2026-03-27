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
#include "xscugic.h"
#include "xil_exception.h"
#include "xtime_l.h"
#include "ff.h"
#include <stdio.h>

/* ---- GPS handle (global for live expression monitoring) ---- */
lwgps_t gps;

/* ---- Test flags (live expression ile izle) ---- */
volatile uint8_t time_received = 0;
volatile uint8_t gga_disabled = 0;

/* ---- UART & GIC ---- */
#define GPS_UART_DEVICE_ID  XPAR_XUARTPS_0_DEVICE_ID
#define INTC_DEVICE_ID      XPAR_SCUGIC_SINGLE_DEVICE_ID
#define UART_INT_IRQ_ID     XPAR_XUARTPS_0_INTR

static XUartPs uart_inst;
static XScuGic IntcInstance;

/* ---- SD Card / FATFS Globals ---- */
static FATFS fatfs;
static FIL log_file;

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


/* ---- UART Interrupt Callback ---- */
static void UartCallback(void *CallBackRef, u32 Event, unsigned int EventData)
{
    uint8_t rx_byte;
    XUartPs *UartInstancePtr = (XUartPs *)CallBackRef;

    /* RECV or TIMEOUT events */
    if (Event == XUARTPS_EVENT_RECV_DATA || Event == XUARTPS_EVENT_RECV_TOUT) {
        /* Read FIFO until empty */
        while (XUartPs_IsReceiveData(UartInstancePtr->Config.BaseAddress)) {
            rx_byte = XUartPs_ReadReg(UartInstancePtr->Config.BaseAddress, XUARTPS_FIFO_OFFSET);
            lwgps_process(&gps, &rx_byte, 1);
        }
    }
}

/* ---- Setup Interrupt System ---- */
static int SetupInterruptSystem(XScuGic *IntcInstancePtr, XUartPs *UartInstancePtr, u16 UartIntrId)
{
    int Status;
    XScuGic_Config *IntcConfig;

    /* Initialize the interrupt controller driver */
    IntcConfig = XScuGic_LookupConfig(INTC_DEVICE_ID);
    if (NULL == IntcConfig) {
        return XST_FAILURE;
    }

    Status = XScuGic_CfgInitialize(IntcInstancePtr, IntcConfig, IntcConfig->CpuBaseAddress);
    if (Status != XST_SUCCESS) {
        return XST_FAILURE;
    }

    /* Connect the CPU exception handlers */
    Xil_ExceptionInit();
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
                                 (Xil_ExceptionHandler)XScuGic_InterruptHandler,
                                 IntcInstancePtr);
    Xil_ExceptionEnable();

    /* Connect the UART interrupt handler to the GIC */
    Status = XScuGic_Connect(IntcInstancePtr, UartIntrId,
                             (Xil_ExceptionHandler)XUartPs_InterruptHandler,
                             (void *)UartInstancePtr);
    if (Status != XST_SUCCESS) {
        return XST_FAILURE;
    }

    /* Set UART handler */
    XUartPs_SetHandler(UartInstancePtr, (XUartPs_Handler)UartCallback, UartInstancePtr);

    /* Enable the interrupt for the UART in the GIC */
    XScuGic_Enable(IntcInstancePtr, UartIntrId);

    /* Set the UART receive timeout and FIFO threshold */
    XUartPs_SetRecvTimeout(UartInstancePtr, 8);    /* 8 byte times timeout */
    XUartPs_SetFifoThreshold(UartInstancePtr, 32); /* RX FIFO threshold */

    /* Enable UART interrupts for RX data and Timeout */
    XUartPs_SetInterruptMask(UartInstancePtr, XUARTPS_IXR_RXOVR | XUARTPS_IXR_TOUT | XUARTPS_IXR_RXFULL);

    return XST_SUCCESS;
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

    if (SetupInterruptSystem(&IntcInstance, &uart_inst, UART_INT_IRQ_ID) != XST_SUCCESS)
        return -1;

    lwgps_init(&gps);

    /* ====== SD KART MOUNT VE DOSYA  ====== */
    FRESULT res;
    res = f_mount(&fatfs, "0:/", 1);
    if (res == FR_OK) {
        /* gps_data.csv dosyasını aç veya oluştur (sonuna yazar) */
        res = f_open(&log_file, "0:/gps_data.csv", FA_OPEN_ALWAYS | FA_WRITE);
        if (res == FR_OK) {
            f_lseek(&log_file, f_size(&log_file)); /* Dosyanın sonuna git */
        }
    }
    /* ====== checksum hesapla ve send et   ====== */
    const char* init_cmds[] = {
        "PAIR062,0,1", /* GGA  */ // and output rate 1 -> 10 hz
        "PAIR062,1,0", /* GLL  */
        "PAIR062,2,0", /* GSA  */
        "PAIR062,3,0", /* GSV  */ //enable
        "PAIR062,4,0", /* RMC  */
        "PAIR062,5,0", /* VTG  */
        "PAIR062,6,0", /* ZDA  */
        "PAIR062,7,0", /* GRS  */
        "PAIR062,8,0", /* GST  */
        "PAIR062,9,0",  /* GNS  */
		"PAIR050,100"  /* set update rate 10 hz  */   //default 1 hz , saniyede 1
    };
    int init_cmd_idx = 0;
    int num_init_cmds = 11;
    
    XTime time_start, time_now;
    XTime_GetTime(&time_start);
    
    /* COUNTS_PER_SECOND, Zynq Global Timer hizina (genellikle CPU frekansinin yarisi) tekabul eder. 
     * Ilk bekleme: 500 ms (Yarim saniye) */
    XTime current_delay_ticks = (COUNTS_PER_SECOND / 2); 
    
    XTime last_sd_write_time;
    XTime_GetTime(&last_sd_write_time);
    


    while(1) {
        /* ==== Non-Blocking (Bloklamayan) NMEA Gonderimi ==== */
        if (init_cmd_idx < num_init_cmds) {
            XTime_GetTime(&time_now);
            if ((time_now - time_start) >= current_delay_ticks) {
                gps_send_nmea(init_cmds[init_cmd_idx]);
                init_cmd_idx++;
                
                /* Sonraki komutlar icin bekleme suresini ayarla ve kronometreyi sifirla */
                current_delay_ticks = (COUNTS_PER_SECOND / 5); /* 200 ms */
                XTime_GetTime(&time_start);
                
                if (init_cmd_idx == num_init_cmds) {
                    gga_disabled = 1; /* Tum ayarlar gonderildi */
                }
            }
        }

        /* ==== Non-Blocking SD Karta Yazma (1 Saniyede Bir) ==== */
        if (gga_disabled == 1 || gps.is_valid) {
            XTime_GetTime(&time_now);
            if ((time_now - last_sd_write_time) >= COUNTS_PER_SECOND) { // 1 Saniye gectiyse
                char write_buf[128];
                UINT bytes_written;
                
                /* Noktali formatta virgulle ayrilmis sekilde GPS verilerini formatla */
                sprintf(write_buf, "Lat: %f, Lon: %f, Sats: %d\n", gps.latitude, gps.longitude, gps.sats_in_use);
                
                res = f_write(&log_file, write_buf, strlen(write_buf), &bytes_written);
                if (res == FR_OK) {
                    f_sync(&log_file); /* Veriyi fiziksel diske flush et (kaydet) */
                }
                
                last_sd_write_time = time_now; /* Sayaci son yazma zamanina guncelle */
            }
        }


        /* 
         * Islemci (CPU) burada kilitlenmez (bos dongude "spin" atmaz)!
         * Eger burada uygulamanizin yapmasi gereken baska islemler varsa, 
         * yavaslama olmadan calismaya devam edebilir.
         */
    }

    return 0;

}
