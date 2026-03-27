/*
 * =====================================================================================
 *
 * Filename:  main.c
 *
 * Description:  GPS NMEA parser using lwgps library (Polling Method)
 * Non-Blocking Delay ile Konfigürasyon ve SD Kart Kayýt Entegrasyonu
 *
 * =====================================================================================
 */
#include <string.h>
#include <stdio.h>
#include "lwgps.h"
#include "xparameters.h"
#include "xuartps.h"
#include "xtime_l.h"
#include "ff.h"

/* ---- Globals ---- */
uint8_t count;
lwgps_t gps;

/* ---- Bayraklar ---- */
volatile uint8_t init_complete = 0; /* Kurulum bitti mi? */

/* ---- UART ---- */
#define GPS_UART_DEVICE_ID  XPAR_XUARTPS_0_DEVICE_ID
static XUartPs uart_inst;

/* ---- SD Card / FATFS Globals ---- */
static FATFS fatfs;
static FIL log_file;

/* ---- GPS modulune NMEA komutu gonder (checksum otomatik) ---- */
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

/* ---- UART byte oku ve parse et ---- */
static void gps_poll(void)
{
    uint8_t rx_byte;

    /* FIFO bosalana kadar oku (10Hz icin while sart) */
    while (XUartPs_IsReceiveData(uart_inst.Config.BaseAddress)) {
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

    /* ====== SD KART MOUNT VE DOSYA AÇMA ====== */
    FRESULT res;
    res = f_mount(&fatfs, "0:/", 1);
    if (res == FR_OK) {
        res = f_open(&log_file, "0:/gps_data_2.csv", FA_OPEN_ALWAYS | FA_WRITE);
        if (res == FR_OK) {
            f_lseek(&log_file, f_size(&log_file)); /* Dosyanýn sonuna git */
        }
    }

    /* ====== NMEA Konfigürasyon Komutlarý ====== */
    const char* init_cmds[] = {
        "PAIR062,0,1", /* GGA Aktif (Yükseklik/Uydu) */
        "PAIR062,1,0", /* GLL Kapalý */
        "PAIR062,2,0", /* GSA Kapalý */
        "PAIR062,3,1", /* GSV Kapalý */
        "PAIR062,4,1", /* RMC kapalý (Hýz) */
        "PAIR062,5,0", /* VTG Kapalý */
        "PAIR062,6,0", /* ZDA Kapalý */
        "PAIR062,7,0", /* GRS Kapalý */
        "PAIR062,8,0", /* GST Kapalý */
        "PAIR062,9,0", /* GNS Kapalý */
        "PAIR050,1000" /* 100-> 10hz ,, 1000-> 1hz default deger */
		//"$PAIR058,30" /* min C/No degeri , -> min 30hz burda */

    };
    int num_init_cmds = 11;
    int init_cmd_idx = 0;

    /* Zamanlayýcý Deðiþkenleri */
    XTime time_now;
    XTime time_init_start;
    XTime last_sd_write_time;

    /* Fix Süresi Ölçümü Ýçin Deðiþkenler */
    XTime fix_start_time, fix_end_time;
    float fix_duration = 0.0;
    uint8_t fix_captured = 0;

    XTime_GetTime(&time_init_start);
    XTime_GetTime(&last_sd_write_time);

    /* Ýlk komut için yarým saniye (500ms) bekleme, modülün kendine gelmesi için */
    XTime current_init_delay = (COUNTS_PER_SECOND / 2);

    /* ====== Ana Döngü ====== */
    while (1) {

            /* 1. UART üzerinden gelen verileri sürekli çek ve ayrýþtýr */
            gps_poll();
            count++;

            /* 2. Non-Blocking Konfigürasyon Gönderimi */
            if (init_complete == 0) {
                XTime_GetTime(&time_now);
                if ((time_now - time_init_start) >= current_init_delay) {

                    gps_send_nmea(init_cmds[init_cmd_idx]);
                    init_cmd_idx++;

                    current_init_delay = (COUNTS_PER_SECOND / 5);
                    XTime_GetTime(&time_init_start);

                    if (init_cmd_idx == num_init_cmds) {
                        init_complete = 1;
                    }
                }
            }

            /* 3. Fix Süresini Yakala ve SD Karta SADECE BÝR KERE Yaz */
            if (lwgps_is_valid(&gps) && fix_captured == 0) {
                XTime_GetTime(&fix_end_time);
                fix_duration = (float)(fix_end_time - fix_start_time) / COUNTS_PER_SECOND;
                fix_captured = 1; /* Bir daha bu bloða girme */

                /* Dosyaya bilgilendirme satýrýný yazdýr */
                char header_buf[64];
                UINT bw;
                sprintf(header_buf, "--- Cihaz Fix Aldi Sure: %.2f sn ---\n", fix_duration);

                res = f_write(&log_file, header_buf, strlen(header_buf), &bw);
                if (res == FR_OK) {
                    f_sync(&log_file); /* Veriyi kalýcý hale getir */
                }
            }



            /* 4. SD Karta Sürekli Koordinat Yazma Ýþlemi */
            if (lwgps_is_valid(&gps)) {
                char write_buf[128];
                UINT bytes_written;

                /* Sadece GPS verilerini formatla (Süreyi çýkardýk) */
                sprintf(write_buf, "%.7f,%.7f,%.2f\n",
                		gps.latitude,
						gps.longitude,
                        gps.altitude);

                res = f_write(&log_file, write_buf, strlen(write_buf), &bytes_written);
                if (res == FR_OK) {
                    f_sync(&log_file);
                }
            }
        }

    return 0;
}
