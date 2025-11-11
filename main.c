#include <msp430.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

// -----------------------------------------------------------------------------
// ----- GLOBALS (SPI + Timestamp from your original main.c)
// -----------------------------------------------------------------------------
#define RX_MAX_LEN 32
#define GPS_MATCH_THRESHOLD_MS 50
#define LASER_PIN BIT0


volatile char    ph_buf[RX_MAX_LEN];
volatile uint8_t ph_idx = 0;
volatile uint8_t ph_packet_ready = 0;

// MSP -> Pi timestamp frame
char    ts_buf[15];
uint8_t ts_len = 0;
uint8_t ts_pos = 0;

// Pi -> MSP echo frame
volatile char    ts_rx_buf[16];
volatile uint8_t ts_rx_idx = 0;
volatile uint8_t ts_rx_ready = 0;

// This is now updated by GPS, not a dummy:
volatile uint32_t latest_utc_ms = 0;

// -----------------------------------------------------------------------------
// ----- GPS + Circular Buffer Globals
// -----------------------------------------------------------------------------
typedef struct {
    uint32_t utc_ms;
    int32_t lat_uDeg;
    int32_t lon_uDeg;
} GPS_Entry;

#define GPS_BUFFER_SIZE 100
char gps_buffer[GPS_BUFFER_SIZE];
volatile int gps_idx = 0;
volatile char new_sentence = 0;

#define GPS_HISTORY_SIZE 128
GPS_Entry gps_history[GPS_HISTORY_SIZE];
uint8_t gps_hist_write = 0;
uint8_t gps_sample_count = 0;

// Debug throttle counter (print every 4th RMC)
uint8_t gps_debug_decimator = 0;

// -----Function Prototypes-----
void Initialize_Clock(void);
void Initialize_Bluetooth_UART(void);
static void init_spi_slave(void);
void Bluetooth_sendString(const char *str);
void Bluetooth_sendChar(char c);
void send_timestamp_to_pi(uint32_t utc_ms);
void Initialize_SBDN_Line(void);

// GPS
void Initialize_GPS_UART_9600(void);
void Initialize_GPS_UART_38400(void);
void GPS_SendPMTK(const char *payload);
void GPS_Tick_Process(void);

// integer to string helpers
void int32_to_str(int32_t val, char *buf);
void uint32_to_str(uint32_t val, char *buf);

// -----------------------------------------------------------------------------
// ----- MAIN
// -----------------------------------------------------------------------------
int main(void)
{
    WDTCTL = WDTPW | WDTHOLD;
    PM5CTL0 &= ~LOCKLPM5;

    Initialize_Clock();
    //Initialize_SBDN_Line();

    // ---------------- GPS FIRST ----------------
    Initialize_GPS_UART_9600();
    __delay_cycles(8000000);

    GPS_SendPMTK("PMTK314,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0"); // RMC only
    __delay_cycles(8000000);

    GPS_SendPMTK("PMTK220,250"); // 4 Hz
    __delay_cycles(8000000);

    GPS_SendPMTK("PMTK251,38400"); // switch baud
    __delay_cycles(8000000);

    Initialize_GPS_UART_38400();
    __delay_cycles(4000000);

    // ---------------- BLE, SBDN then SPI ----------------
    Initialize_Bluetooth_UART();

    init_spi_slave();
    __delay_cycles(2000000);

    __enable_interrupt();

    // Allow phone time to connect (temporary debugging)
    __delay_cycles(16000000);

    Bluetooth_sendString("[SYSTEM] Ready. GPS+SPI+BLE Active.\r\n");

    while(1){
        // Handle $PH packet from Pi
        if (ph_packet_ready){
            char local[RX_MAX_LEN];

            __disable_interrupt();
            strcpy(local, ph_buf);
            ph_packet_ready = 0;
            __enable_interrupt();

            // Example: $PH,0012765250,00123,017#
            char *token = strtok(local, ",");   // "$PH"
            token = strtok(NULL, ",");          // timestamp
            uint32_t event_utc_ms = (uint32_t)atol(token);

            // Debug: show timestamp received from Pi
            Bluetooth_sendString("[PI → MSP] Received Timestamp: ");
            char dbg_pi[16];
            uint32_to_str(event_utc_ms, dbg_pi);
            Bluetooth_sendString(dbg_pi);
            Bluetooth_sendString("\r\n");

            // Initial clock sync case
            if(event_utc_ms < 1000){
                send_timestamp_to_pi(latest_utc_ms);
                continue;
            }

            // Always echo back current MSP timestamp to Pi
            send_timestamp_to_pi(latest_utc_ms);

            token = strtok(NULL, ",");          // area (tenths)
            uint16_t area = (uint16_t)atoi(token);

            token = strtok(NULL, "#");          // depth (tenths)
            uint16_t depth = (uint16_t)atoi(token);

            GPS_Entry* match = GPS_FindClosest(event_utc_ms);
            if(match == NULL){
                Bluetooth_sendString("[MSP] No valid GPS match\r\n");
                continue;
            }

            // Debug: show matched GPS timestamp
            Bluetooth_sendString("[MSP] Matched GPS Timestamp: ");
            char dbg_match[16];
            uint32_to_str(match->utc_ms, dbg_match);
            Bluetooth_sendString(dbg_match);
            Bluetooth_sendString("\r\n");

            // Zero-pad area to 5 digits
            char area_out[6];
            area_out[0] = (area / 10000) % 10 + '0';
            area_out[1] = (area / 1000)  % 10 + '0';
            area_out[2] = (area / 100)   % 10 + '0';
            area_out[3] = (area / 10)    % 10 + '0';
            area_out[4] = (area % 10)         + '0';
            area_out[5] = '\0';

            // Zero-pad depth to 4 digits
            char depth_out[5];
            depth_out[0] = (depth / 1000) % 10 + '0';
            depth_out[1] = (depth / 100)  % 10 + '0';
            depth_out[2] = (depth / 10)   % 10 + '0';
            depth_out[3] = (depth % 10)       + '0';
            depth_out[4] = '\0';

            // Convert GPS integers
            char latbuf[16];
            char lonbuf[16];
            int32_to_str(match->lat_uDeg, latbuf);
            int32_to_str(match->lon_uDeg, lonbuf);

            // Final Bluetooth Output (timestamp removed)
            Bluetooth_sendString(area_out);
            Bluetooth_sendChar(',');
            Bluetooth_sendString(depth_out);
            Bluetooth_sendChar(',');
            Bluetooth_sendString(latbuf);
            Bluetooth_sendChar(',');
            Bluetooth_sendString(lonbuf);
            Bluetooth_sendString("#\r\n");
        }

        // Handle timestamp echo
        if (ts_rx_ready){
            Bluetooth_sendString("[PI → MSP] Timestamp Echo: ");
            Bluetooth_sendString((char*)ts_rx_buf);
            Bluetooth_sendString("\r\n");
            ts_rx_ready = 0;
        }

        // Process GPS if new RMC arrived
        GPS_Tick_Process();
    }

}

// -----------------------------------------------------------------------------
// ----- Clock
// -----------------------------------------------------------------------------
void Initialize_Clock(void)
{
    __bis_SR_register(SCG0);
    CSCTL3 = SELREF__REFOCLK;
    CSCTL0 = 0;
    CSCTL1 = DCORSEL_3;
    CSCTL2 = FLLD_0 + 243;
    __delay_cycles(3);
    __bic_SR_register(SCG0);

    while(CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1));
}

// -----------------------------------------------------------------------------
// ----- Bluetooth UART
// -----------------------------------------------------------------------------
void Initialize_Bluetooth_UART(void)
{
    P4SEL0 |= BIT2 | BIT3;
    P4SEL1 &= ~(BIT2 | BIT3);

    UCA1CTLW0 = UCSWRST | UCSSEL__SMCLK;
    UCA1BR0 = 4;
    UCA1BR1 = 0;
    UCA1MCTLW = UCOS16 | UCBRF_5 | 0x5500;
    UCA1CTLW0 &= ~UCSWRST;
}

void Bluetooth_sendChar(char c)
{
    while(!(UCA1IFG & UCTXIFG));
    UCA1TXBUF = c;
}

void Bluetooth_sendString(const char* str)
{
    while(*str) Bluetooth_sendChar(*str++);
}

void Initialize_SBDN_Line(void){
    // ----- LASER ENABLE ON P2.0 -----
    P2SEL0 &= ~BIT0;   // Ensure GPIO mode
    P2SEL1 &= ~BIT0;
    P2DIR  |= BIT0;    // Set P2.0 as output
    P2OUT  |= BIT0;    // Drive HIGH → Laser ON
}

// -----------------------------------------------------------------------------
// ----- SPI SLAVE
// -----------------------------------------------------------------------------
static void init_spi_slave(void)
{
    P1SEL0 |= (BIT0 | BIT1 | BIT2 | BIT3);
    P1SEL1 &= ~(BIT0 | BIT1 | BIT2 | BIT3);

    UCB0CTLW0 = UCSWRST;
    UCB0CTLW0 |= UCSYNC | UCMSB | UCCKPH;
    UCB0CTLW0 &= ~UCSWRST;
    UCB0IE |= UCRXIE;
}

// -----------------------------------------------------------------------------
// ----- Timestamp Send to Pi
// -----------------------------------------------------------------------------
void send_timestamp_to_pi(uint32_t utc_ms)
{
    ts_buf[0] = '@'; ts_buf[1] = 'T'; ts_buf[2] = 'S'; ts_buf[3] = ',';

    int i;
    for(i = 13; i >= 4; i--)
    {
        ts_buf[i] = (utc_ms % 10) + '0';
        utc_ms /= 10;
    }
    ts_buf[14] = '#';

    ts_len = 15;
    ts_pos = 0;
}

// -----------------------------------------------------------------------------
// ----- GPS UART Init
// -----------------------------------------------------------------------------
void Initialize_GPS_UART_9600(void)
{
    P1SEL0 |= BIT6 | BIT7;
    P1SEL1 &= ~(BIT6 | BIT7);

    UCA0CTLW0 = UCSWRST | UCSSEL__SMCLK;
    UCA0BRW = 52;
    UCA0MCTLW = 0x4911;
    UCA0CTLW0 &= ~UCSWRST;
    UCA0IE |= UCRXIE;
}

void Initialize_GPS_UART_38400(void)
{
    UCA0CTLW0 |= UCSWRST;
    UCA0CTLW0 |= UCSSEL__SMCLK;

    UCA0BRW = 13;
    UCA0MCTLW = UCOS16 | (0x4A << 8);
    UCA0CTLW0 &= ~UCSWRST;
    UCA0IE |= UCRXIE;
}

static void GPS_SendRaw(const char *s)
{
    while(*s)
    {
        while(!(UCA0IFG & UCTXIFG));
        UCA0TXBUF = *s++;
    }
}

void GPS_SendPMTK(const char *payload)
{
    uint8_t sum = 0;
    const char *p = payload;
    while(*p) sum ^= *p++;

    GPS_SendRaw("$");
    GPS_SendRaw(payload);
    GPS_SendRaw("*");

    const char hex[]="0123456789ABCDEF";
    char cs[3] = { hex[(sum>>4)&0xF], hex[sum&0xF], 0 };

    GPS_SendRaw(cs);
    GPS_SendRaw("\r\n");
}

// ----- GPS Processing
void GPS_Tick_Process(void){
    if(!new_sentence) return;
    new_sentence = 0;

    // Only accept RMC sentences
    if(memcmp(gps_buffer, "$GPRMC", 6) != 0) return;

    char buf[GPS_BUFFER_SIZE];
    strcpy(buf, gps_buffer);

    char *p = buf;
    p = strchr(p, ','); if(!p) return; p++;

    // UTC
    char *utc = p;
    p = strchr(p, ','); if(!p) return; *p++ = '\0';

    // Status
    char status = *p;
    p = strchr(p, ','); if(!p) return; p++;
    if(status != 'A') return;

    // Latitude
    char *lat = p;
    p = strchr(p, ','); if(!p) return; *p++ = '\0';
    char latHem = *p;
    p = strchr(p, ','); if(!p) return; p++;

    // Longitude
    char *lon = p;
    p = strchr(p, ','); if(!p) return; *p++ = '\0';
    char lonHem = *p;

    // UTC → ms
    uint32_t hh = (utc[0]-'0')*10u + (utc[1]-'0');
    uint32_t mm = (utc[2]-'0')*10u + (utc[3]-'0');
    uint32_t ss = (utc[4]-'0')*10u + (utc[5]-'0');
    uint32_t ms = 0;
    if(utc[6] == '.') ms = ((utc[7]-'0')*100u) + ((utc[8]-'0')*10u) + (utc[9]-'0');

    latest_utc_ms = ((hh*3600u + mm*60u + ss)*1000u) + ms;

    // Store minimal position as-is (converted exactly as original code)
    // ---- Convert Latitude ddmm.mmmm → degrees * 1e6 ----
    float f_lat = atof(lat);
    int32_t lat_deg = (int32_t)(f_lat / 100);
    float lat_min = f_lat - (lat_deg * 100);
    int32_t lat_uDeg = (int32_t)((lat_deg + (lat_min / 60.0f)) * 1000000.0f);
    if(latHem == 'S') lat_uDeg = -lat_uDeg;

    // ---- Convert Longitude dddmm.mmmm → degrees * 1e6 ----
    float f_lon = atof(lon);
    int32_t lon_deg = (int32_t)(f_lon / 100);
    float lon_min = f_lon - (lon_deg * 100);
    int32_t lon_uDeg = (int32_t)((lon_deg + (lon_min / 60.0f)) * 1000000.0f);
    if(lonHem == 'W') lon_uDeg = -lon_uDeg;

    gps_history[gps_hist_write].utc_ms = latest_utc_ms;
    gps_history[gps_hist_write].lat_uDeg = lat_uDeg;
    gps_history[gps_hist_write].lon_uDeg = lon_uDeg;

    gps_hist_write = (gps_hist_write + 1) % GPS_HISTORY_SIZE;
    if (gps_sample_count < GPS_HISTORY_SIZE) gps_sample_count++;

    // Debug Print every 4th update
    gps_debug_decimator++;
    if(gps_debug_decimator >= 4){
        gps_debug_decimator = 0;
        char num[16];

        Bluetooth_sendString("[GPS] UTC(ms)=");
        uint32_to_str(latest_utc_ms, num);
        Bluetooth_sendString(num);
        Bluetooth_sendString("\r\n");
    }
}

GPS_Entry* GPS_FindClosest(uint32_t event_utc_ms)
{
    uint8_t i;
    uint8_t idx = gps_hist_write;
    uint8_t count = (gps_sample_count < GPS_HISTORY_SIZE) ? gps_sample_count : GPS_HISTORY_SIZE;

    if(count == 0)
        return NULL;

    GPS_Entry* best = NULL;
    uint32_t best_diff = 0xFFFFFFFF;

    for(i = 0; i < count; i++)
    {
        idx = (idx == 0) ? (GPS_HISTORY_SIZE - 1) : (idx - 1);

        uint32_t diff = (gps_history[idx].utc_ms > event_utc_ms) ?
                        (gps_history[idx].utc_ms - event_utc_ms) :
                        (event_utc_ms - gps_history[idx].utc_ms);

        if(diff < best_diff)
        {
            best_diff = diff;
            best = &gps_history[idx];
        }
    }

    // Only return match if within acceptable timing window
    if(best_diff <= GPS_MATCH_THRESHOLD_MS)
        return best;

    return NULL; // No good match → treat event has no GPS lock
}


// -----------------------------------------------------------------------------
// ----- Integer → String Helpers
// -----------------------------------------------------------------------------
void int32_to_str(int32_t val, char *buf)
{
    char tmp[12];
    int i = 0, j = 0;
    if(val < 0) { buf[j++] = '-'; val = -val; }
    do { tmp[i++] = (val % 10) + '0'; val /= 10; } while(val);
    while(i--) buf[j++] = tmp[i];
    buf[j] = '\0';
}

void uint32_to_str(uint32_t val, char *buf)
{
    char tmp[12];
    int i = 0, j = 0;
    do { tmp[i++] = (val % 10) + '0'; val /= 10; } while(val);
    while(i--) buf[j++] = tmp[i];
    buf[j] = '\0';
}

// -----------------------------------------------------------------------------
// ----- GPS UART ISR
// -----------------------------------------------------------------------------
#pragma vector=EUSCI_A0_VECTOR
__interrupt void USCI_A0_ISR(void)
{
    char c = UCA0RXBUF;
    if(c == '$') { gps_idx = 0; gps_buffer[gps_idx++] = c; }
    else if(c == '\n') { gps_buffer[gps_idx] = '\0'; new_sentence = 1; }
    else if(c != '\r' && gps_idx < GPS_BUFFER_SIZE - 1) { gps_buffer[gps_idx++] = c; }
}


// -----------------------------------------------------------------------------
// ----- SPI ISR
// -----------------------------------------------------------------------------
#pragma vector = EUSCI_B0_VECTOR
__interrupt void EUSCI_B0_SPI_ISR(void)
{
    char b = UCB0RXBUF;

    if (b == '$') { ph_idx = 0; ph_buf[ph_idx++] = b; }
    else if (ph_idx > 0 && ph_idx < (RX_MAX_LEN - 1))
    {
        ph_buf[ph_idx++] = b;
        if (b == '#') { ph_buf[ph_idx] = '\0'; ph_packet_ready = 1; ph_idx = 0; }
    }
    else if (b == '@') { ts_rx_idx = 0; ts_rx_buf[ts_rx_idx++] = b; }
    else if (ts_rx_idx > 0 && ts_rx_idx < sizeof(ts_rx_buf)-1)
    {
        ts_rx_buf[ts_rx_idx++] = b;
        if (b == '#') { ts_rx_buf[ts_rx_idx] = '\0'; ts_rx_ready = 1; ts_rx_idx = 0; }
    }

    if (ts_len > 0 && ts_pos < ts_len)
    {
        UCB0TXBUF = ts_buf[ts_pos++];
        if (ts_pos >= ts_len) { ts_len = 0; ts_pos = 0; }
    }
    else UCB0TXBUF = 0x00;
}
