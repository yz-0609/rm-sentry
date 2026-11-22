#include "bsp_can.h"
#include "main.h"
#include "memory.h"
#include "stdlib.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

/* can instance ptrs storage, used for recv callback */
// 在CAN产生接收中断会遍历数组,选出hcan和rxid与发生中断的实例相同的那个,调用其回调函数
// @todo: 后续为每个CAN总线单独添加一个can_instance指针数组,提高回调查找的性能
static CANInstance *can_instance[CAN_MX_REGISTER_CNT] = {NULL};
static uint8_t idx; // 全局CAN实例索引,每次有新的模块注册会自增

volatile CAN_ErrorTrace g_can_error_trace[DEVICE_CAN_CNT];
volatile CAN_RxStats g_can_rx_stats[DEVICE_CAN_CNT];

/* CAN1 使用过滤器 0–13，CAN2 使用 14–27，各自按模块编号奇偶分配 FIFO。 */
static void CANAddFilter(const CANInstance *instance)
{
    static uint8_t next_bank[DEVICE_CAN_CNT] = {0, MX_CAN_FILTER_CNT / 2};
    const uint8_t bus = instance->can_handle == &hcan1 ? 0 : 1;
    const uint8_t bank_limit = (bus + 1) * (MX_CAN_FILTER_CNT / 2);
    if (next_bank[bus] >= bank_limit)
        Error_Handler();

    // 16 位列表模式下四个半字都是匹配槽。重复写入同一个标准数据帧 ID。
    const uint32_t filter_id = instance->rx_id << 5;
    CAN_FilterTypeDef filter = {
        .FilterIdHigh = filter_id,
        .FilterIdLow = filter_id,
        .FilterMaskIdHigh = filter_id,
        .FilterMaskIdLow = filter_id,
        .FilterMode = CAN_FILTERMODE_IDLIST,
        .FilterScale = CAN_FILTERSCALE_16BIT,
        .FilterFIFOAssignment = (instance->tx_id & 1) ? CAN_FILTER_FIFO0 : CAN_FILTER_FIFO1,
        .FilterBank = next_bank[bus],
        .FilterActivation = CAN_FILTER_ENABLE,
        .SlaveStartFilterBank = MX_CAN_FILTER_CNT / 2,
    };
    if (HAL_CAN_ConfigFilter(instance->can_handle, &filter) != HAL_OK)
        Error_Handler();
    next_bank[bus]++;
}

static void CANServiceStart(CAN_HandleTypeDef *hcan)
{
    const uint32_t notifications = CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO1_MSG_PENDING |
                                   CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_RX_FIFO1_OVERRUN |
                                   CAN_IT_ERROR | CAN_IT_ERROR_WARNING | CAN_IT_ERROR_PASSIVE |
                                   CAN_IT_BUSOFF | CAN_IT_LAST_ERROR_CODE;
    if (HAL_CAN_Start(hcan) != HAL_OK || HAL_CAN_ActivateNotification(hcan, notifications) != HAL_OK)
        Error_Handler();
}

CANInstance *CANRegister(CAN_Init_Config_s *config)
{
    if (!config || (config->can_handle != &hcan1 && config->can_handle != &hcan2) ||
        config->tx_id > 0x7ff || config->rx_id > 0x7ff)
        Error_Handler();
    if (!idx)
    {
        CANServiceStart(&hcan1);
        CANServiceStart(&hcan2);
        LOGINFO("[bsp_can] CAN Service Init");
    }
    if (idx >= CAN_MX_REGISTER_CNT) // 超过最大实例数
    {
        while (1)
            LOGERROR("[bsp_can] CAN instance exceeded MAX num, consider balance the load of CAN bus");
    }
    for (size_t i = 0; i < idx; i++)
    { // 重复注册 | id重复
        if (can_instance[i]->rx_id == config->rx_id && can_instance[i]->can_handle == config->can_handle)
        {
            while (1)
                LOGERROR("[}bsp_can] CAN id crash ,tx [%d] or rx [%d] already registered", &config->tx_id, &config->rx_id);
        }
    }
    
    CANInstance *instance = (CANInstance *)malloc(sizeof(CANInstance)); // 分配空间
    if (!instance)
        Error_Handler();
    memset(instance, 0, sizeof(CANInstance));                           // 分配的空间未必是0,所以要先清空
    // 进行发送报文的配置
    instance->txconf.StdId = config->tx_id; // 发送id
    instance->txconf.IDE = CAN_ID_STD;      // 使用标准id,扩展id则使用CAN_ID_EXT(目前没有需求)
    instance->txconf.RTR = CAN_RTR_DATA;    // 发送数据帧
    instance->txconf.DLC = 0x08;            // 默认发送长度为8
    // 设置回调函数和接收发送id
    instance->can_handle = config->can_handle;
    instance->tx_id = config->tx_id; // 好像没用,可以删掉
    instance->rx_id = config->rx_id;
    instance->can_module_callback = config->can_module_callback;
    instance->id = config->id;

    CANAddFilter(instance);         // 添加CAN过滤器规则
    can_instance[idx++] = instance; // 将实例保存到can_instance中

    return instance; // 返回can实例指针
}

/* @todo 目前似乎封装过度,应该添加一个指向tx_buff的指针,tx_buff不应该由CAN instance保存 */
/* 如果让CANinstance保存txbuff,会增加一次复制的开销 */
uint8_t CANTransmit(CANInstance *_instance, float timeout)
{
    static uint32_t busy_count;
    static volatile float wait_time __attribute__((unused)); // for cancel warning
    float dwt_start = DWT_GetTimeline_ms();
    while (HAL_CAN_GetTxMailboxesFreeLevel(_instance->can_handle) == 0) // 等待邮箱空闲
    {
        if (DWT_GetTimeline_ms() - dwt_start > timeout) // 超时
        {
            LOGWARNING("[bsp_can] CAN MAILbox full! failed to add msg to mailbox. Cnt [%d]", busy_count);
            busy_count++;
            return 0;
        }
    }
    wait_time = DWT_GetTimeline_ms() - dwt_start;
    // tx_mailbox会保存实际填入了这一帧消息的邮箱,但是知道是哪个邮箱发的似乎也没啥用
    if (HAL_CAN_AddTxMessage(_instance->can_handle, &_instance->txconf, _instance->tx_buff, &_instance->tx_mailbox))
    {
        LOGWARNING("[bsp_can] CAN bus BUS! cnt:%d", busy_count);
        busy_count++;
        return 0;
    }
    return 1; // 发送成功
}

void CANSetDLC(CANInstance *_instance, uint8_t length)
{
    // 发送长度错误!检查调用参数是否出错,或出现野指针/越界访问
    if (length > 8 || length == 0) // 安全检查
        while (1)
            LOGERROR("[bsp_can] CAN DLC error! check your code or wild pointer");
    _instance->txconf.DLC = length;
}

// RX 和 SCE 中断使用相同抢占优先级，不会同时写入同一路 CAN 的记录。
void CANRecordErrorIRQ(CAN_HandleTypeDef *hcan)
{
    const uint8_t bus = hcan == &hcan1 ? 0 : 1;
    volatile CAN_ErrorTrace *trace = &g_can_error_trace[bus];
    if (trace->frozen)
        return;

    CAN_TypeDef *can = hcan->Instance;
    const uint32_t msr = can->MSR;
    const uint32_t esr = can->ESR;
    const uint32_t rf0r = can->RF0R;
    const uint32_t rf1r = can->RF1R;
    if (!(msr & CAN_MSR_ERRI) && !(esr & CAN_ESR_BOFF) &&
        !(rf0r & CAN_RF0R_FOVR0) && !(rf1r & CAN_RF1R_FOVR1))
        return;

    const CAN_ErrorEvent event = {
        .tick_ms = HAL_GetTick(),
        .cycle_count = DWT->CYCCNT,
        .esr = esr,
        .tsr = can->TSR,
        .msr = msr,
        .rf0r = rf0r,
        .rf1r = rf1r,
        .tx_tir = {can->sTxMailBox[0].TIR, can->sTxMailBox[1].TIR, can->sTxMailBox[2].TIR},
        .rx_dispatched = g_can_rx_stats[bus].dispatched,
    };
    const uint32_t count = trace->count;
    if (count == 0)
        trace->first_event = event;
    trace->events[count % CAN_ERROR_TRACE_DEPTH] = event;
    __DMB();
    trace->count = count + 1;
    if (esr & CAN_ESR_BOFF)
        trace->frozen = 1;
}

static void CANFIFOxCallback(CAN_HandleTypeDef *hcan, uint32_t fifo)
{
    volatile CAN_RxStats *stats = &g_can_rx_stats[hcan == &hcan1 ? 0 : 1];
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    // 每个 FIFO 深度为 3，限制单次回调处理量，未取完的帧会再次触发中断。
    for (uint8_t i = 0; i < 3 && HAL_CAN_GetRxFifoFillLevel(hcan, fifo); ++i)
    {
        if (HAL_CAN_GetRxMessage(hcan, fifo, &header, data) != HAL_OK)
        {
            stats->read_failed++;
            break;
        }
        if (header.IDE != CAN_ID_STD || header.RTR != CAN_RTR_DATA || header.DLC > sizeof(data))
        {
            stats->rejected++;
            continue;
        }
        for (size_t j = 0; j < idx; ++j)
        {
            CANInstance *instance = can_instance[j];
            if (hcan == instance->can_handle && header.StdId == instance->rx_id)
            {
                if (instance->can_module_callback)
                {
                    instance->rx_len = header.DLC;
                    memcpy(instance->rx_buff, data, header.DLC);
                    instance->can_module_callback(instance);
                    stats->dispatched++;
                }
                break;
            }
        }
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}
