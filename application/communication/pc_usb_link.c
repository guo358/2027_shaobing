#include "pc_usb_link.h"
#include "main.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

volatile PcUsbDebug g_pc_usb_debug;
#if PC_LINK_ENABLE
#define RX_CAPACITY 512U
static uint8_t queue[RX_CAPACITY];
static uint32_t rx_time[RX_CAPACITY];
static volatile uint16_t write_pos,read_pos;
static volatile bool ready, reset_requested;
static PcParser parser;
static PcUsbSnapshot published;
static PcState state;
static PcAimConfig aim_config;
static bool state_ready;
static uint8_t tx[PC_STATE_BYTES]; /* USB异步发送期间保持不变 */
static uint32_t last_tx, last_aim_count;

void PcUsbReceiveISR(const uint8_t *bytes,uint32_t len)
{
    if (!ready || !bytes || reset_requested) return;
    unsigned free_bytes=(read_pos+RX_CAPACITY-write_pos-1U)%RX_CAPACITY;
    if (len>free_bytes) { ++g_pc_usb_debug.rx_overflows; reset_requested=true; return; }
    uint32_t now=HAL_GetTick();
    uint16_t w=write_pos;
    for (uint32_t i=0;i<len;++i) { queue[w]=bytes[i]; rx_time[w]=now; w=(w+1U)%RX_CAPACITY; }
    __DMB(); write_pos=w;
    g_pc_usb_debug.rx_bytes+=len;
}
void PcUsbDisconnectISR(void) { reset_requested=true; }
void PcUsbInit(void)
{
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    ready=false; write_pos=read_pos=0; reset_requested=false;
    PcParserInit(&parser); memset(&published,0,sizeof(published));
    memset((void *)&g_pc_usb_debug,0,sizeof(g_pc_usb_debug));
    state_ready=false; last_tx=last_aim_count=0; aim_config=PcAimDefaults();
    ready=true; __set_PRIMASK(mask);
}
void PcUsbRead(PcUsbSnapshot *out)
{
    if (!out) return;
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    *out=published;
    if (reset_requested) memset(out,0,sizeof(*out));
    __set_PRIMASK(mask);
    uint32_t now=HAL_GetTick();
    if (!out->target_valid || (uint32_t)(now-out->target_received_ms)>=PC_TARGET_TIMEOUT_MS) {
        out->target_valid=false; memset(&out->target,0,sizeof(out->target)); memset(&out->aim,0,sizeof(out->aim));
    }
    if (!out->nav_valid || (uint32_t)(now-out->nav_received_ms)>=PC_NAV_TIMEOUT_MS) {
        out->nav_valid=false; memset(&out->navigation,0,sizeof(out->navigation));
    }
}
void PcUsbSetState(const PcState *s)
{
    uint8_t check[PC_STATE_BYTES];
    if (!PcStateEncode(s,check)) return;
    uint32_t mask=__get_PRIMASK(); __disable_irq(); state=*s; state_ready=true; __set_PRIMASK(mask);
}
void PcUsbTaskStep(void)
{
    if (!ready) return;
    if (reset_requested) {
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        read_pos=write_pos; PcParserInit(&parser); memset(&published,0,sizeof(published));
        state_ready=false; last_aim_count=0; reset_requested=false; __set_PRIMASK(mask);
    }
    /* 单生产者(USB ISR)/单消费者(本任务)；限定本轮处理量，避免抢占控制预算。 */
    for (unsigned n=0;n<RX_CAPACITY && read_pos!=write_pos;++n) {
        uint16_t r=read_pos; __DMB(); uint8_t b=queue[r]; uint32_t t=rx_time[r];
        __DMB(); read_pos=(r+1U)%RX_CAPACITY;
        PcParserFeed(&parser,&b,1,t);
    }
    uint32_t now=HAL_GetTick();
    PcUsbSnapshot next={0};
    next.target_valid=PcTargetRead(&parser,now,&next.target);
    next.nav_valid=PcNavigationRead(&parser,now,&next.navigation);
    next.target_received_ms=parser.target_ms; next.nav_received_ms=parser.nav_ms;
#if PC_AIM_ENABLE
    /* 每个新视觉帧最多计算一次，避免1ms任务重复运行弹道迭代。 */
    if (next.target_valid && parser.target_count!=last_aim_count) {
        last_aim_count=parser.target_count;
        if (PcAimSolve(&next.target,&aim_config,(now-parser.target_ms)*0.001f,&next.aim)) ++g_pc_usb_debug.aim_ok;
        else ++g_pc_usb_debug.aim_failed;
    } else if (next.target_valid) next.aim=published.aim;
#endif
    uint32_t mask=__get_PRIMASK(); __disable_irq(); published=next; __set_PRIMASK(mask);
    g_pc_usb_debug.target_frames=parser.target_count; g_pc_usb_debug.nav_frames=parser.nav_count;
    g_pc_usb_debug.crc_errors=parser.crc_errors; g_pc_usb_debug.invalid_frames=parser.invalid_frames;
    if ((uint32_t)(now-last_tx)<20) return;
    last_tx=now;
    PcState snapshot;
    mask=__get_PRIMASK(); __disable_irq(); bool have_state=state_ready; snapshot=state; __set_PRIMASK(mask);
    if (!have_state) return;
    /* CDC DeInit在USB中断中释放class句柄；检查到提交期间不能让它抢占。 */
    mask=__get_PRIMASK(); __disable_irq();
    USBD_CDC_HandleTypeDef *cdc=(USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state!=USBD_STATE_CONFIGURED || !cdc) ++g_pc_usb_debug.tx_not_ready;
    else if (cdc->TxState) ++g_pc_usb_debug.tx_busy;
    else if (PcStateEncode(&snapshot,tx)) {
        uint8_t result=CDC_Transmit_FS(tx,PC_STATE_BYTES);
        if (result==USBD_OK) ++g_pc_usb_debug.tx_started;
        else if (result==USBD_BUSY) ++g_pc_usb_debug.tx_busy;
        else ++g_pc_usb_debug.tx_not_ready;
    }
    __set_PRIMASK(mask);
}
#else
void PcUsbReceiveISR(const uint8_t *bytes,uint32_t len) { (void)bytes; (void)len; }
void PcUsbDisconnectISR(void) {}
void PcUsbInit(void) {}
void PcUsbTaskStep(void) {}
void PcUsbRead(PcUsbSnapshot *out) { if (out) memset(out,0,sizeof(*out)); }
void PcUsbSetState(const PcState *state) { (void)state; }
#endif
