#include "main.h"
#include "HostComm.h"
#include "host_protocol.h"
#include "MotorFeedback.h"
#include "MotorControl.h"
#include "DBusSys.h"
#include "RLControl.h"
#include <math.h>
#include <string.h>

volatile uint32_t test_count, test_failures, test_results[1024];
#define CHECK(c) do {uint32_t n=test_count++; if (!(c)) {test_failures++; if(n<1024) test_results[n]=__LINE__;}} while(0)
MockSCB_t mock_scb;
static uint32_t now, notifications, receive_starts, abort_rx, abort_tx, cache_invalidates, cache_cleans;
static HAL_StatusTypeDef next_receive, next_transmit;
static DMA_HandleTypeDef rx_dma = {.Init.Mode=DMA_CIRCULAR}, tx_dma;
UART_HandleTypeDef huart10 = {.Instance=USART10, .hdmarx=&rx_dma, .hdmatx=&tx_dma};
static uint8_t *hardware_rx;
static const uint8_t *hardware_tx;
static uint16_t hardware_tx_size;
static MotorFeedback_t mock_feedback;
static RobotControlStatus_t mock_control;
static bool feedback_available, control_available;
static uint32_t interrupt_starts, interrupt_sends, legacy_hooks;
static uint16_t interrupt_capacity;
TestRemote_t remoter;
osThreadId_t HostCommHandle = (void *)1;
osMessageQueueId_t RLCommandQueueHandle = (void *)2;
static RLCommand_t queue_command;
static bool queue_ready;
int xQueueOverwrite(void *queue,const void *message)
{
    if (queue != RLCommandQueueHandle) return 0;
    queue_command = *(const RLCommand_t *)message;queue_ready = true;return 1;
}
int osMessageQueueGet(osMessageQueueId_t queue,void *message,uint8_t *priority,uint32_t timeout)
{
    (void)priority;(void)timeout;
    if (queue != RLCommandQueueHandle || !queue_ready) return -1;
    *(RLCommand_t *)message=queue_command;queue_ready=false;return osOK;
}
uint32_t osMessageQueueGetCapacity(osMessageQueueId_t queue) {(void)queue;return 1;}
uint32_t osMessageQueueGetMsgSize(osMessageQueueId_t queue) {(void)queue;return sizeof(RLCommand_t);}

uint32_t HAL_GetTick(void) {return now;}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart,uint8_t *data,uint16_t size)
{
    (void)uart; receive_starts++; hardware_rx=data; rx_dma.remaining=size;
    HAL_StatusTypeDef result=next_receive; next_receive=HAL_OK; return result;
}
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *uart,const uint8_t *data,uint16_t size)
{
    (void)uart; hardware_tx=data; hardware_tx_size=size;
    HAL_StatusTypeDef result=next_transmit; next_transmit=HAL_OK; return result;
}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart) {(void)uart; abort_rx++; return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *uart) {(void)uart; abort_tx++; return HAL_OK;}
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *uart,uint8_t *data,uint16_t size)
{(void)uart;(void)data;interrupt_starts++;interrupt_capacity=size;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,const uint8_t *data,uint16_t size)
{(void)uart;(void)data;(void)size;interrupt_sends++;return HAL_OK;}
void SCB_InvalidateDCache_by_Addr(uint32_t *address,int32_t size)
{CHECK(((uintptr_t)address&31U)==0U && size>0 && (size&31)==0);cache_invalidates++;}
void SCB_CleanDCache_by_Addr(uint32_t *address,int32_t size)
{CHECK(((uintptr_t)address&31U)==0U && size>0 && (size&31)==0);cache_cleans++;}
bool MotorFeedback_GetLatest(MotorFeedback_t *out) {*out=mock_feedback; return feedback_available;}
bool MotorControl_GetStatus(RobotControlStatus_t *out) {*out=mock_control; return control_available;}
osThreadId_t osThreadGetId(void) {return (void *)1;}
uint32_t osThreadGetStackSpace(osThreadId_t thread) {(void)thread; return 2048;}
uint32_t osThreadFlagsSet(osThreadId_t thread,uint32_t flags) {(void)thread; return flags;}
uint32_t osThreadFlagsWait(uint32_t flags,uint32_t options,uint32_t timeout)
{(void)flags;(void)options;(void)timeout;return 0;}
void osDelay(uint32_t ticks) {(void)ticks;}

/* Exercise the actual transport and task helpers, replacing only HAL/RTOS I/O. */
#include "uart_bsp.c"
#include "uart_api.c"
#include "host_link.c"
#include "ScrewControl.c"
#include "ClawControl.c"
#include "RLControl.c"
#include "HostComm.c"

static uint32_t delivered;
static uint32_t delivered_sequence;
static uint16_t delivered_length;
static uint8_t delivered_payload[HOST_PROTOCOL_MAX_PAYLOAD];
static void Capture(const HostFrame_t *frame,void *context)
{
    (void)context; delivered++; delivered_sequence=frame->sequence;
    delivered_length=frame->length; memcpy(delivered_payload,frame->payload,frame->length);
}
uint8_t golden_frame[69];
uint8_t golden_feedback[161];
uint8_t golden_claw_feedback[162];
uint8_t golden_compact_feedback[156], golden_compact_full_feedback[162];

static void TestProtocol(void)
{
    CHECK(HostProtocol_Crc32((const uint8_t *)"123456789",9)==0xCBF43926U);
    uint8_t payload[256], frame[271], joined[542];
    for(unsigned int i=0;i<256;i++) payload[i]=(uint8_t)i;
    payload[3]=0xA5;payload[4]=0x5A;payload[5]=0x0D;payload[6]=0x0A;
    const uint16_t lengths[]={0,1,2,4,9,36,128,255,256};
    for(unsigned int n=0;n<sizeof(lengths)/sizeof(lengths[0]);n++) {
        HostParser_t state={0}; uint16_t length=lengths[n];
        size_t size=HostProtocol_Encode(HOST_CMD_TARGET,0xBA98,payload,length,frame,sizeof(frame));
        CHECK(size==length+13U);
        delivered=0;
        for(size_t i=0;i<size;i++) HostProtocol_Feed(&state,frame+i,1,100,Capture,NULL);
        CHECK(delivered==1 && delivered_sequence==0xBA98 && delivered_length==length);
        CHECK(memcmp(payload,delivered_payload,length)==0 && state.used==0);
    }
    CHECK(HostProtocol_Encode(1,0,payload,257,frame,sizeof(frame))==0);
    CHECK(HostProtocol_Encode(1,0,payload,36,frame,48)==0);
    CHECK(HostProtocol_Encode(1,0,NULL,1,frame,sizeof(frame))==0);
    HostParser_t state={0};
    size_t size=HostProtocol_Encode(3,77,NULL,0,frame,sizeof(frame));
    memcpy(joined,frame,size); memcpy(joined+size,frame,size);
    delivered=0; HostProtocol_Feed(&state,joined,size*2,100,Capture,NULL);
    CHECK(delivered==2);
    uint8_t noise[]={0,0xA5,0xA5,0,0xA5};
    HostProtocol_Feed(&state,noise,sizeof(noise),100,Capture,NULL);
    HostProtocol_Feed(&state,frame,size,100,Capture,NULL);
    CHECK(delivered==3);
    frame[3]^=1; HostProtocol_Feed(&state,frame,size,100,Capture,NULL);
    CHECK(delivered==3 && state.crc_errors==1);
    frame[3]^=1; frame[size-1]=0;
    HostProtocol_Feed(&state,frame,size,100,Capture,NULL);
    CHECK(delivered==3 && state.format_errors==1);
    size=HostProtocol_Encode(3,99,NULL,0,frame,sizeof(frame));
    uint8_t oversized[]={0xA5,0x5A,1,0,0,1,1};
    HostProtocol_Feed(&state,oversized,sizeof(oversized),100,Capture,NULL);
    HostProtocol_Feed(&state,frame,size,100,Capture,NULL);
    CHECK(delivered==4 && state.format_errors==2);
    uint8_t hidden[]={0xA5,0x5A,1,0,0,255,0};
    HostProtocol_Feed(&state,hidden,sizeof(hidden),UINT32_MAX-50U,Capture,NULL);
    HostProtocol_Feed(&state,frame,size,UINT32_MAX-50U,Capture,NULL);
    CHECK(delivered==4);
    HostProtocol_Expire(&state,51,Capture,NULL);
    CHECK(delivered==5 && state.partial_timeouts==1 && state.used==0);
    HostProtocol_Feed(&state,frame,5,500,Capture,NULL);
    HostProtocol_Reset(&state);
    HostProtocol_Feed(&state,frame,size,501,Capture,NULL);
    CHECK(delivered==6);
    uint8_t bytes[4];HostProtocol_WriteFloat(bytes,-1.5f);
    CHECK(HostProtocol_ReadU32(bytes)==0xBFC00000U && HostProtocol_ReadFloat(bytes)==-1.5f);
    memset(payload,0,56);payload[0]=2;
    HostProtocol_WriteU32(payload+4,0x12345678);HostProtocol_WriteU32(payload+8,7);
    HostProtocol_WriteU32(payload+12,1234567890);HostProtocol_WriteU32(payload+16,77);
    for(unsigned int i=0;i<9;i++) HostProtocol_WriteFloat(payload+20+4*i,(float)i/10.0f);
    CHECK(HostProtocol_Encode(1,65535,payload,56,golden_frame,sizeof(golden_frame))==69);
}

static uart_port_t *test_port;
static void NotifyTest(void) {notifications++;}
static void ReceiveUntil(uint16_t position)
{
    rx_dma.remaining=UART_DMA_RX_SIZE-position;HAL_UARTEx_RxEventCallback(&huart10,0);
}

static void TestTransport(void)
{
    uart_port_config_t config={.huart=&huart10,.notify_from_isr=NotifyTest};
    CHECK(uart_port_open(&config,&test_port)==UART_OK && receive_starts==1);
    uart_port_t *duplicate=NULL;
    CHECK(uart_port_open(&config,&duplicate)==UART_BUSY && duplicate==NULL);
    for(unsigned int i=0;i<UART_DMA_RX_SIZE;i++) hardware_rx[i]=(uint8_t)i;
    ReceiveUntil(3);ReceiveUntil(3);
    uint8_t out[2048]; CHECK(uart_port_read(test_port,out,sizeof(out))==3 && out[2]==2);
    ReceiveUntil(512);ReceiveUntil(1000);ReceiveUntil(40);
    CHECK(uart_port_read(test_port,out,sizeof(out))==1061);
    CHECK(out[0]==3 && out[1020]==255 && out[1021]==0 && out[1060]==39);
    mock_scb.CCR=SCB_CCR_DC_Msk;
    ReceiveUntil(50);CHECK(cache_invalidates==1);
    uart_port_read(test_port,out,sizeof(out));
    ReceiveUntil(512);ReceiveUntil(0);ReceiveUntil(512);ReceiveUntil(0);ReceiveUntil(512);
    CHECK(atomic_load(&test_port->overflowed) && atomic_load(&test_port->rx_overflows)==1);
    CHECK(uart_port_poll(test_port,100) && uart_port_read(test_port,out,sizeof(out))==0);
    ReceiveUntil(600);CHECK(uart_port_read(test_port,out,sizeof(out))==88);
    HAL_UART_ErrorCallback(&huart10);ReceiveUntil(700);
    CHECK(uart_port_poll(test_port,200) && abort_rx==1 && abort_tx==1 && receive_starts==2);
    ReceiveUntil(6); CHECK(uart_port_read(test_port,out,sizeof(out))==6);
    HAL_UART_ErrorCallback(&huart10);next_receive=HAL_ERROR;
    CHECK(uart_port_poll(test_port,300) && !atomic_load(&test_port->rx_running));
    CHECK(!uart_port_poll(test_port,399));
    CHECK(uart_port_poll(test_port,400) && atomic_load(&test_port->rx_running));
    uint8_t tx[]={1,2,3};
    CHECK(uart_port_send(test_port,tx,sizeof(tx),500)==UART_OK && hardware_tx_size==3 && cache_cleans==1);
    tx[0]=9;CHECK(hardware_tx[0]==1);
    CHECK(uart_port_send(test_port,tx,sizeof(tx),501)==UART_BUSY && hardware_tx[0]==1);
    HAL_UART_TxCpltCallback(&huart10);
    CHECK(uart_port_send(test_port,tx,sizeof(tx),510)==UART_OK && hardware_tx[0]==9);
    CHECK(!uart_port_poll(test_port,611) && test_port->tx_timeouts==1 && !atomic_load(&test_port->tx_busy));
    next_transmit=HAL_ERROR;
    CHECK(uart_port_send(test_port,tx,sizeof(tx),612)==UART_ERROR && !atomic_load(&test_port->tx_busy));
    CHECK(uart_port_send(test_port,NULL,1,612)==UART_ERROR);
    CHECK(uart_port_send(test_port,tx,289,612)==UART_ERROR);
    uart_port_stats_t stats;uart_port_get_stats(test_port,&stats);
    CHECK(stats.rx_overflows==1 && stats.uart_errors==2 && stats.rx_restarts==2);
    CHECK(stats.tx_timeouts==1 && stats.tx_errors==1 && notifications>5);
}

static void Deliver(HostLink_t *link,const HostFrame_t *incoming)
{
    uint8_t bytes[HOST_PROTOCOL_MAX_FRAME];
    size_t size=HostProtocol_Encode(incoming->command,incoming->sequence,incoming->payload,
                                    incoming->length,bytes,sizeof(bytes));
    HostLink_Feed(link,bytes,size,now);
}

static void Sample(HostLink_t *link,uint32_t epoch,uint32_t sequence)
{
    mock_control=(RobotControlStatus_t){.publish_time_ms=now,.mode=ROBOT_MODE_RL,
        .remote_online=1,.control_epoch=epoch};
    mock_feedback=(MotorFeedback_t){.sequence=sequence,.publish_time_ms=now};
    for(unsigned int i=0;i<9;i++) mock_feedback.motor[i]=(MotorFeedbackItem_t){
        .position=(float)i/10.0f,.torque=-0.5f,.valid=1,.error_code=1,.last_receive_time_ms=now};
    HostLink_UpdateControl(link,&mock_control,now);
    HAL_UART_TxCpltCallback(&huart10);
    HostLink_SendFeedback(link,&mock_feedback,&mock_control,now);
}

static void Session(HostLink_t *link,uint32_t id)
{
    uint8_t payload[8]={2};HostProtocol_WriteU32(payload+4,id);
    HostFrame_t frame={.command=HOST_CMD_SESSION,.sequence=10,.length=8,.payload=payload};
    Deliver(link,&frame);
}

static void Target(HostLink_t *link,uint16_t sequence,uint32_t generated,uint32_t reference,uint32_t epoch)
{
    uint8_t payload[56]={2};HostProtocol_WriteU32(payload+4,link->session_id);
    HostProtocol_WriteU32(payload+8,epoch);HostProtocol_WriteU32(payload+12,generated);
    HostProtocol_WriteU32(payload+16,reference);
    for(unsigned int i=0;i<9;i++) HostProtocol_WriteFloat(payload+20+4*i,(float)i/10.0f);
    HostProtocol_WriteFloat(payload+20+4*2,0.0f);
    HostProtocol_WriteFloat(payload+20+4*7,0.0f);
    HostFrame_t frame={.command=HOST_CMD_TARGET,.sequence=sequence,.length=56,.payload=payload};
    Deliver(link,&frame);
}

static void TestBusiness(void)
{
    HostLink_t link;HostLink_Init(&link,test_port);now=1000;
    HostFrame_t heartbeat={.command=HOST_CMD_HEARTBEAT,.sequence=123};
    Deliver(&link,&heartbeat);CHECK(link.heartbeat_pending);
    HostLink_SendHeartbeatReply(&link,now);
    CHECK(hardware_tx_size==17 && hardware_tx[2]==0x83 && HostProtocol_ReadU16(hardware_tx+3)==123);
    CHECK(HostProtocol_ReadU32(hardware_tx+7)==now);
    uint8_t bytes[HOST_FEEDBACK_PAYLOAD_SIZE];BuildFeedbackPayload(&link,NULL,NULL,bytes,now);
    CHECK(bytes[0]==2 && bytes[2]==255 && bytes[3]==255 && isnan(HostProtocol_ReadFloat(bytes+40)) && bytes[51]==0);
    Sample(&link,7,77);
    Target(&link,65535,1234567890,77,7);
    CHECK(link.stats.last_rejection==RL_REASON_SESSION && !link.command_updated);
    Session(&link,0x12345678);
    CHECK(link.session_valid && link.session_generation==1 && link.session_reply_pending);
    HAL_UART_TxCpltCallback(&huart10);HostLink_SendHeartbeatReply(&link,now);
    CHECK(hardware_tx_size==29 && hardware_tx[2]==0x84 && HostProtocol_ReadU32(hardware_tx+15)==7);
    Target(&link,65535,1234567890,77,7);
    RLCommand_t command;
    CHECK(HostLink_TakeCommand(&link,&command) && command.reference_time_ms==1000 && command.generated_time_ms==1234567890);
    CHECK(command.motor[0].position==0 && command.motor[2].torque_ff==0 && command.session_generation==1);
    CHECK(!HostLink_TakeCommand(&link,&command));
    CHECK(HostLink_TakeObservedTarget(&link,&command) && !HostLink_TakeObservedTarget(&link,&command));
    BuildFeedbackPayload(&link,&mock_feedback,&mock_control,bytes,now);
    CHECK(bytes[1]==0x3FU && bytes[2]==1 && HostProtocol_ReadU32(bytes+16)==0x12345678);
    CHECK(HostProtocol_ReadU16(bytes+24)==65535 && HostProtocol_ReadFloat(bytes+136)>0.79f && bytes[147]==1);
    CHECK(HostProtocol_Encode(2,77,bytes,148,golden_feedback,sizeof(golden_feedback))==161);
    Target(&link,65535,1234567890,77,7);
    CHECK(link.stats.last_rejection==RL_REASON_SEQUENCE && link.stats.duplicate_or_old==1);
    Target(&link,0,1234567891,77,7);
    CHECK(HostLink_TakeCommand(&link,&command) && command.sequence==0);
    Target(&link,3,1234567892,77,7);
    CHECK(link.stats.missing_sequences==2 && HostLink_TakeCommand(&link,&command));
    Target(&link,2,1234567893,77,7);CHECK(link.stats.last_rejection==RL_REASON_SEQUENCE);
    Target(&link,4,1,77,7);CHECK(link.stats.last_rejection==RL_REASON_SEQUENCE);
    Target(&link,4,1234567893,77,6);CHECK(link.stats.last_rejection==RL_REASON_MODE);
    now=1201;mock_control.publish_time_ms=now;HostLink_UpdateControl(&link,&mock_control,now);
    Target(&link,5,1234567894,77,7);CHECK(link.stats.last_rejection==RL_REASON_REFERENCE);
    Sample(&link,7,78);Target(&link,6,1234567895,78,7);
    CHECK(HostLink_TakeCommand(&link,&command));
    mock_feedback.sequence=79;mock_feedback.motor[0].valid=0;
    HAL_UART_TxCpltCallback(&huart10);HostLink_SendFeedback(&link,&mock_feedback,&mock_control,now);
    Target(&link,7,1234567896,79,7);CHECK(link.stats.last_rejection==RL_REASON_FEEDBACK);
    mock_control.control_epoch=8;HostLink_UpdateControl(&link,&mock_control,now);
    Target(&link,8,1234567897,78,8);CHECK(link.stats.last_rejection==RL_REASON_REFERENCE);
    Sample(&link,8,80);Target(&link,9,1234567898,80,8);
    CHECK(HostLink_TakeCommand(&link,&command) && command.control_epoch==8);
    uint32_t generation=link.session_generation;
    now+=501;HostLink_Expire(&link,now);
    CHECK(!link.session_valid && link.session_generation!=generation);
    Target(&link,10,1234567899,80,8);CHECK(link.stats.last_rejection==RL_REASON_SESSION);
    Session(&link,0x87654321);CHECK(link.session_valid && link.session_id==0x87654321);
    HostLink_Feed(&link,golden_frame,5,now);CHECK(link.parser.used==5);
    HostLink_ResetInput(&link);CHECK(link.parser.used==0 && !link.session_valid);
    HostLinkStats_t stats;HostLink_GetStats(&link,&stats);CHECK(stats.valid_frames>10 && stats.rejected_commands>5);
    HAL_UART_TxCpltCallback(&huart10);
}

static RLCommand_t ValidRL(uint16_t sequence)
{
    RLCommand_t target={.sequence=sequence,.session_id=99,.session_generation=10,
        .control_epoch=RLControl_GetEpoch(),.receive_time_ms=now,.reference_time_ms=now,
        .reference_sequence=1,.generated_time_ms=1234567890};
    for(unsigned int i=0;i<9;i++) {
        target.motor[i].position=(float)i/10.0f;
        target.motor[i].torque_ff=0.8f;
    }
    target.motor[2].torque_ff=target.motor[7].torque_ff=0.0f;
    return target;
}

static void FreshAll(void)
{
    for(unsigned int i=0;i<9;i++) mock_feedback.motor[i]=(MotorFeedbackItem_t){
        .position=0.2f,.torque=0.5f,.valid=1,.error_code=1,.last_receive_time_ms=now};
}

static void Apply(RLCommand_t target,MotorCommand_t commands[9])
{
    xQueueOverwrite(RLCommandQueueHandle,&target);RLControl_Update(&mock_feedback,commands);
}

static void TestRL(void)
{
    now=2000;RLControl_Reset();RLControl_SetHostSession(10);FreshAll();
    left_state=(ScrewControlState_t){.stop_latched=1,.status=SCREW_STATUS_STALL_LOCK};
    remoter.online=0;MotorCommand_t commands[9]={0};
    RLCommand_t target=ValidRL(65534);Apply(target,commands);
    RLControlReport_t out;RLControl_GetReport(&out);
    CHECK(out.have_applied && out.applied_sequence==65534 && out.reason==RL_REASON_NONE);
    CHECK(commands[0].mode==MOTOR_COMMAND_POSITION_SPEED && commands[6].target.position>0.59f);
    CHECK(commands[2].target.torque_ff==0 && commands[3].target.torque_ff==0.8f && commands[8].target.kp==0);
    target=ValidRL(65535);target.motor[2].torque_ff=13;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_LIMIT && out.rejected_motor==2 && out.applied_sequence==65534);
    CHECK(commands[0].target.position==0.2f && commands[2].target.torque_ff==0 && commands[8].target.torque_ff==0);
    now+=20;FreshAll();mock_feedback.motor[0].position=0.9f;RLControl_Update(&mock_feedback,commands);
    CHECK(commands[0].target.position==0.2f); /* Capture once, not chasing changing feedback. */
    const float wrist_limit=3.14159265358979323846f;
    target=ValidRL(0);target.motor[1].position=-wrist_limit;target.motor[6].position=wrist_limit;
    Apply(target,commands);
    CHECK(RLControl_GetStatus(NULL)==TARGET_STATUS_ACTIVE);
    CHECK(commands[1].target.position==-wrist_limit && commands[6].target.position==wrist_limit);
    target.motor[1].position=wrist_limit;target.motor[6].position=-wrist_limit;Apply(target,commands);
    CHECK(RLControl_GetStatus(NULL)==TARGET_STATUS_ACTIVE);
    target.motor[6].position=nextafterf(-wrist_limit,-INFINITY);Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_LIMIT && out.rejected_motor==6);
    target.motor[6].position=0.6f;target.motor[1].position=nextafterf(wrist_limit,INFINITY);Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_LIMIT && out.rejected_motor==1);
    target=ValidRL(0);target.motor[4].position=2.2f;Apply(target,commands);
    CHECK(RLControl_GetStatus(NULL)==TARGET_STATUS_LIMIT);
    target=ValidRL(1);target.motor[4].position=NAN;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_INVALID);
    target=ValidRL(2);target.control_epoch--;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_MODE);
    target=ValidRL(3);target.session_generation=9;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_SESSION);
    target=ValidRL(4);target.receive_time_ms=now-201;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_EXPIRED);
    target=ValidRL(5);target.reference_time_ms=now-201;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_REFERENCE);
    target=ValidRL(6);target.reference_time_ms=1999;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_REFERENCE);
    target=ValidRL(7);mock_feedback.motor[8].valid=0;Apply(target,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_FEEDBACK && commands[8].target.torque_ff==0);
    FreshAll();target=ValidRL(8);Apply(target,commands);now+=201;FreshAll();RLControl_Update(&mock_feedback,commands);
    RLControl_GetReport(&out);CHECK(out.reason==RL_REASON_EXPIRED && commands[2].target.torque_ff==0);
    RLControl_SetHostSession(11);RLControl_Update(&mock_feedback,commands);RLControl_GetReport(&out);
    CHECK(!out.have_received && !out.have_applied);
    RLControl_SetHostSession(10);RLControl_Reset();
    for(unsigned int i=0;i<=26;i++) {
        now+=20;FreshAll();target=ValidRL((uint16_t)i);Apply(target,commands);
    }
    RLControl_GetReport(&out);
    CHECK(out.reason==RL_REASON_TOOL_LOCK && commands[3].target.torque_ff==0 && commands[8].target.torque_ff==0);
    target=ValidRL(30);target.motor[3].torque_ff=target.motor[8].torque_ff=0;Apply(target,commands);
    CHECK(ScrewControl_GetRLStatus(0)==SCREW_STATUS_IDLE && ScrewControl_GetRLStatus(1)==SCREW_STATUS_IDLE);
    /* Real protocol -> task publication helper -> real queue consumer -> motor targets. */
    now+=20;FreshAll();queue_ready=false;HostLink_Init(&host_link,test_port);
    CHECK(!HostComm_IsOnline());
    Sample(&host_link,RLControl_GetEpoch(),900);Session(&host_link,123);
    Target(&host_link,40,5000000,900,RLControl_GetEpoch());PublishHostState();
    CHECK(HostComm_IsOnline());
    CHECK(queue_ready && queue_command.session_id==123);
    RLControl_Update(&mock_feedback,commands);RLControl_GetReport(&out);
    CHECK(!queue_ready && out.have_applied && out.applied_sequence==40 && commands[6].enabled);
    mock_control.rl=out;mock_control.publish_time_ms=now;
    uint8_t payload[HOST_FEEDBACK_PAYLOAD_SIZE];BuildFeedbackPayload(&host_link,&mock_feedback,&mock_control,payload,now);
    CHECK((payload[28]&2)!=0 && HostProtocol_ReadU16(payload+26)==40);
    CHECK(left_state.stop_latched && left_state.status==SCREW_STATUS_STALL_LOCK);
    HAL_UART_TxCpltCallback(&huart10);
    now += HOST_SESSION_TIMEOUT_MS + 1U;
    HostLink_Expire(&host_link,now);PublishHostState();
    CHECK(!HostComm_IsOnline());
}

static void LegacyHook(uint8_t *data,uint32_t size)
{(void)data;legacy_hooks+=size;}

static void TestPortManagement(void)
{
    uint8_t scratch[100]={0};uart_port_t *unused=NULL;
    CHECK(uart_port_open(NULL,&unused)==UART_ERROR && unused==NULL);
    CHECK(uart_port_open(NULL,NULL)==UART_ERROR);
    CHECK(uart_port_read(NULL,scratch,sizeof(scratch))==0);
    CHECK(uart_port_send(NULL,scratch,1,now)==UART_ERROR && !uart_port_poll(NULL,now));
    uart_port_stats_t stats={.rx_bytes=123};uart_port_get_stats(NULL,&stats);
    CHECK(stats.rx_bytes==0);
    UART_HandleTypeDef sbus={.Instance=UART5},teach={.Instance=USART1};
    uart_msg_t sbus_message={.huart=&sbus,.pBuffer=scratch,.Len=25};
    uart_rx_t sbus_receiver={.rx_msg=&sbus_message};
    CHECK(uart_rx_hook_reg(&sbus_receiver,LegacyHook)==UART_OK);
    CHECK(uart_rx_init(&sbus_receiver)==UART_OK && interrupt_capacity==25);
    HAL_UARTEx_RxEventCallback(&sbus,12);
    CHECK(sbus_receiver.count==1 && sbus_message.Len==12 && interrupt_capacity==25 && legacy_hooks==12);
    HAL_UART_ErrorCallback(&sbus);
    CHECK(interrupt_capacity==25 && interrupt_starts==3);
    uart_msg_t teach_message={.huart=&teach,.pBuffer=scratch,.Len=100};
    uart_rx_t teach_receiver={.rx_msg=&teach_message};
    CHECK(uart_rx_init(&teach_receiver)==UART_OK);
    HAL_UARTEx_RxEventCallback(&teach,28);
    CHECK(teach_receiver.count==1 && teach_message.Len==28 && interrupt_capacity==100);
    uart_port_config_t occupied={.huart=&sbus};
    CHECK(uart_port_open(&occupied,&unused)==UART_BUSY && unused==NULL);
    uart_msg_t conflict={.huart=&huart10,.pBuffer=scratch,.Len=25};
    uart_rx_t conflicting_receiver={.rx_msg=&conflict};
    CHECK(uart_rx_init(&conflicting_receiver)==UART_ERROR);
    CHECK(uart_tx_send_IT(&conflict)==UART_ERROR);
    CHECK(uart_tx_send_IT(&sbus_message)==UART_OK && interrupt_sends==1);
    DMA_HandleTypeDef second_rx={.Init.Mode=DMA_CIRCULAR},second_tx;
    UART_HandleTypeDef second={.Instance=USART2,.hdmarx=&second_rx,.hdmatx=&second_tx};
    uart_port_config_t second_config={.huart=&second,.notify_from_isr=NotifyTest};
    uart_port_t *second_port=NULL;
    CHECK(uart_port_open(&second_config,&second_port)==UART_OK && second_port!=test_port);
    CHECK(test_port->dma_rx!=second_port->dma_rx && test_port->dma_tx!=second_port->dma_tx);
    second_port->dma_rx[0]=0xAA;second_port->dma_rx[1]=0xBB;second_rx.remaining=UART_DMA_RX_SIZE-2;
    HAL_UARTEx_RxEventCallback(&second,2);
    CHECK(uart_port_read(second_port,scratch,sizeof(scratch))==2 && scratch[1]==0xBB);
    CHECK(uart_port_read(test_port,scratch,sizeof(scratch))==0);
    HAL_UART_TxCpltCallback(&huart10);
    CHECK(uart_port_send(second_port,scratch,2,now)==UART_OK);
    CHECK(uart_port_send(test_port,scratch,2,now)==UART_OK);
    CHECK(uart_port_send(second_port,scratch,2,now)==UART_BUSY);
    HAL_UART_TxCpltCallback(&huart10);
    CHECK(uart_port_send(second_port,scratch,2,now)==UART_BUSY);
    HAL_UART_TxCpltCallback(&second);
    CHECK(uart_port_send(second_port,scratch,2,now)==UART_OK);
    uint32_t first_errors=atomic_load(&test_port->uart_errors);
    HAL_UART_ErrorCallback(&second);
    CHECK(atomic_load(&test_port->uart_errors)==first_errors && atomic_load(&second_port->uart_errors)==1);
    CHECK(uart_port_poll(second_port,now));
    UART_HandleTypeDef third={.Instance=USART3,.hdmarx=&second_rx,.hdmatx=&second_tx};
    uart_port_config_t third_config={.huart=&third};
    CHECK(uart_port_open(&third_config,&unused)==UART_BUSY && unused==NULL);
    /* A callback without a registered IT receiver must not dereference NULL. */
    HAL_UARTEx_RxEventCallback(&third,1);HAL_UART_ErrorCallback(&third);
    CHECK(uart_msg_cheak(NULL)==UART_ERROR);
}

static void TestRLClaws(void)
{
    now=8000;RLControl_Reset();RLControl_SetHostSession(10);FreshAll();
    MotorCommand_t commands[9]={0};
    RLCommand_t target=ValidRL(1);
    target.motor[2].torque_ff=0.8f;
    Apply(target,commands);
    CHECK(RLControl_GetStatus(NULL)==TARGET_STATUS_LIMIT && commands[2].target.torque_ff==0);
    target.motor[2].torque_ff=1.0f;target.motor[7].torque_ff=-1.0f;
    Apply(target,commands);
    CHECK(commands[2].target.torque_ff==8.0f && commands[7].target.torque_ff==-8.0f);
    CHECK(RLControl_GetClawClampedMask()==0);
    CHECK(RLControl_GetClawStates()==(CLAW_FEEDBACK_CLOSING|(CLAW_FEEDBACK_OPENING<<3)));
    for(unsigned int i=0;i<=15;i++) {
        now+=20;FreshAll();target.receive_time_ms=target.reference_time_ms=now;
        mock_feedback.motor[2].position=0.22f;mock_feedback.motor[7].position=0.18f;
        Apply(target,commands);
        if(i==0) {
            CHECK(commands[2].target.torque_ff==6.0f && commands[7].target.torque_ff==-6.0f);
        }
    }
    CHECK(commands[2].target.torque_ff==0 && commands[7].target.torque_ff==0);
    CHECK(RLControl_GetClawClampedMask()==1);
    CHECK(RLControl_GetClawStates()==(CLAW_FEEDBACK_CLOSED|(CLAW_FEEDBACK_OPEN<<3)));
    Apply(target,commands);
    CHECK(commands[2].target.torque_ff==0 && RLControl_GetClawClampedMask()==1);

    target.motor[2].torque_ff=target.motor[7].torque_ff=0;
    Apply(target,commands);
    CHECK(RLControl_GetClawClampedMask()==1);
    target.motor[7].torque_ff=-1.0f;Apply(target,commands);
    CHECK(commands[7].target.torque_ff==0); /* Repeated OPEN at a confirmed endpoint. */
    target.motor[2].torque_ff=-1.0f;Apply(target,commands);
    CHECK(commands[2].target.torque_ff==-8.0f && RLControl_GetClawClampedMask()==0);
    now+=20;FreshAll();target.receive_time_ms=target.reference_time_ms=now;
    mock_feedback.motor[2].torque=-10.0f;
    Apply(target,commands);
    RLControlReport_t out;RLControl_GetReport(&out);
    CHECK(commands[2].target.torque_ff==0 && out.reason==RL_REASON_TOOL_LOCK && out.rejected_motor==2);
    CHECK((RLControl_GetClawStates() & 7U)==CLAW_FEEDBACK_FAULT);
    target.motor[2].torque_ff=0;Apply(target,commands);
    target.motor[2].torque_ff=-1;FreshAll();Apply(target,commands);
    CHECK(commands[2].target.torque_ff==-8.0f);
    now+=201;FreshAll();RLControl_Update(&mock_feedback,commands);
    CHECK(commands[2].target.torque_ff==0 && RLControl_GetClawClampedMask()==0);
    target.receive_time_ms=target.reference_time_ms=now;
    Apply(target,commands);
    CHECK(commands[2].target.torque_ff==0);
}

static void TestClawFeedback(void)
{
    HostLink_t link;
    HostLink_Init(&link, test_port);
    link.session_valid = true;
    RobotControlStatus_t control = {
        .mode = ROBOT_MODE_RL, .remote_online = 1, .publish_time_ms = 1000,
        .claw_clamped_mask = 1, .claw_states = CLAW_FEEDBACK_CLOSED | (CLAW_FEEDBACK_OPEN << 3)
    };
    uint8_t payload[HOST_FEEDBACK_PAYLOAD_SIZE];
    BuildFeedbackPayload(&link, NULL, &control, payload, 1000);
    CHECK(payload[39] == 0x21U);
    CHECK(payload[148] == (CLAW_FEEDBACK_CLOSED | (CLAW_FEEDBACK_OPEN << 3)));
    CHECK(HostProtocol_Encode(2, 78, payload, sizeof(payload),
                              golden_claw_feedback, sizeof(golden_claw_feedback)) == 162);
    BuildFeedbackPayload(&link, NULL, &control, payload, 1101);
    CHECK(payload[39] == 0U);
    control.claw_clamped_mask = 2;
    BuildFeedbackPayload(&link, NULL, &control, payload, 1000);
    CHECK(payload[39] == 0x22U);
    control.remote_online = 0;
    BuildFeedbackPayload(&link, NULL, &control, payload, 1000);
    CHECK(payload[39] == 0U);
    control.remote_online = 1;
    link.session_valid = false;
    BuildFeedbackPayload(&link, NULL, &control, payload, 1000);
    CHECK(payload[39] == 0U);
    link.session_valid = true;
    control.mode = ROBOT_MODE_TEACH;
    BuildFeedbackPayload(&link, NULL, &control, payload, 1000);
    CHECK(payload[39] == 0U);
}

static void TestCompactFeedback(void)
{
    HostLink_t link;
    HostLink_Init(&link, test_port);
    now = 10000;
    FreshAll();
    mock_feedback.sequence = 48;
    mock_feedback.publish_time_ms = now;
    RobotControlStatus_t control = {
        .mode = ROBOT_MODE_RL, .remote_online = 1, .publish_time_ms = now,
        .control_epoch = 7, .target_status = TARGET_STATUS_LIMIT,
        .claw_clamped_mask = 1, .claw_states = CLAW_FEEDBACK_CLOSED | (CLAW_FEEDBACK_OPEN << 3),
        .rl = {.session_id = 123, .have_received = 1, .have_applied = 1, .applied_sequence = 12,
               .generated_time_ms = 12345, .receive_time_ms = 9950, .rejected_motor = 2,
               .reason = RL_REASON_LIMIT},
    };
    Session(&link, 123);
    link.target_seen = true;
    link.stats.last_target_sequence = 13;
    link.stats.last_rejection = RL_REASON_REFERENCE;
    link.stats.feedback_sent = 1;
    HAL_UART_TxCpltCallback(&huart10);
    HostLink_SendFeedback(&link, &mock_feedback, &control, now);
    CHECK(hardware_tx_size == 162 && !link.compact_feedback);
    memcpy(golden_compact_full_feedback, hardware_tx, sizeof(golden_compact_full_feedback));

    uint32_t generation = link.session_generation;
    uint8_t request[8] = {2, 1};
    HostProtocol_WriteU32(request + 4, 123);
    HostFrame_t hello = {.command=HOST_CMD_SESSION,.sequence=14,.length=8,.payload=request};
    Deliver(&link, &hello);
    CHECK(link.compact_feedback && link.session_generation == generation);
    HAL_UART_TxCpltCallback(&huart10);
    HostLink_SendFeedback(&link, &mock_feedback, &control, now);
    CHECK(hardware_tx_size == 156);
    CHECK((hardware_tx[8] & 0xE0U) == 0xA0U);
    CHECK(memcmp(hardware_tx + 41, golden_compact_full_feedback + 47, 108) == 0);
    memcpy(golden_compact_feedback, hardware_tx, sizeof(golden_compact_feedback));
    link.stats.feedback_sent = 50;
    HAL_UART_TxCpltCallback(&huart10);
    HostLink_SendFeedback(&link, &mock_feedback, &control, now);
    CHECK(hardware_tx_size == 162);
    control.mode = ROBOT_MODE_TEACH;
    HAL_UART_TxCpltCallback(&huart10);
    HostLink_SendFeedback(&link, &mock_feedback, &control, now);
    CHECK(hardware_tx_size == 161);
    Session(&link, 456);
    CHECK(!link.compact_feedback && link.session_generation != generation);
    HAL_UART_TxCpltCallback(&huart10);
}

static void TestFeedbackScheduling(void)
{
    HostLink_t link;
    HostLink_Init(&link, test_port);
    HostFeedbackTx_t tx = {0};
    now = 12000;
    RobotControlStatus_t control = {.mode = ROBOT_MODE_IDLE, .publish_time_ms = now};
    feedback_available = false;
    link.heartbeat_pending = true;
    SendHostFrames(&link, &tx, &control);
    CHECK(hardware_tx[2] == 0x83U && !link.heartbeat_pending && link.stats.feedback_sent == 0);

    feedback_available = true;
    FreshAll();
    mock_feedback.sequence = 10;
    mock_feedback.publish_time_ms = now;
    link.heartbeat_pending = true;
    SendHostFrames(&link, &tx, &control);
    now++;
    SendHostFrames(&link, &tx, &control);
    CHECK(tx.pending && link.stats.feedback_skipped == 0 && link.history_written == 0);

    HAL_UART_TxCpltCallback(&huart10);
    now++;
    SendHostFrames(&link, &tx, &control);
    CHECK(!tx.pending && link.heartbeat_pending && hardware_tx[2] == HOST_CMD_FEEDBACK);
    CHECK(HostProtocol_ReadU32(hardware_tx + 15) == 10 && HostProtocol_ReadU32(hardware_tx + 19) == 2);
    CHECK(link.stats.feedback_sent == 1 && link.history_written == 1 && link.history[0].sequence == 10);

    HAL_UART_TxCpltCallback(&huart10);
    now = 12016;
    SendHostFrames(&link, &tx, &control);
    CHECK(hardware_tx[2] == 0x83U && !link.heartbeat_pending && link.stats.feedback_sent == 1);

    now = 12020;
    mock_feedback.sequence = 11;
    mock_feedback.publish_time_ms = now;
    SendHostFrames(&link, &tx, &control);
    CHECK(tx.pending && link.stats.feedback_skipped == 0);
    now = 12040;
    mock_feedback.sequence = 12;
    mock_feedback.publish_time_ms = now;
    SendHostFrames(&link, &tx, &control);
    CHECK(tx.pending && tx.snapshot.sequence == 12 && link.stats.feedback_skipped == 1);
    HAL_UART_TxCpltCallback(&huart10);
    SendHostFrames(&link, &tx, &control);
    CHECK(link.stats.feedback_sent == 2 && link.history[1].sequence == 12);
    HAL_UART_TxCpltCallback(&huart10);

    now = 12080;
    mock_feedback.sequence = 14;
    mock_feedback.publish_time_ms = now;
    SendHostFrames(&link, &tx, &control);
    HAL_UART_TxCpltCallback(&huart10);
    SendHostFrames(&link, &tx, &control);
    CHECK(link.stats.feedback_sent == 3 && link.stats.feedback_skipped == 2);
    CHECK(link.history_written == 3 && link.history[2].sequence == 14);

    now = 12100;
    mock_feedback.sequence = 15;
    mock_feedback.publish_time_ms = now;
    next_transmit = HAL_ERROR;
    SendHostFrames(&link, &tx, &control);
    SendHostFrames(&link, &tx, &control);
    CHECK(!tx.pending && link.stats.feedback_sent == 3 &&
          link.stats.feedback_skipped == 3 && link.stats.tx_failures == 1);
}

void TestMain(void) {TestProtocol();TestTransport();TestBusiness();TestRL();TestPortManagement();TestRLClaws();TestClawFeedback();TestCompactFeedback();TestFeedbackScheduling();}
