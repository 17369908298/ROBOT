#pragma once
#include <cstdint>

using std::uint8_t;
using std::uint16_t;
using std::uint32_t;

using TickType_t = uint32_t;
constexpr TickType_t pdMS_TO_TICKS(uint32_t milliseconds) { return milliseconds; }
TickType_t xTaskGetTickCount();
void vTaskDelayUntil(TickType_t *last, TickType_t period);

namespace Sentry
{
template <class T> struct Snapshot {};
}

namespace App::Onmi
{
struct GimbalMotionStatus {};
struct VisionTrackingStatus {};
extern Sentry::Snapshot<GimbalMotionStatus> gimbalMotionStatus;
extern Sentry::Snapshot<VisionTrackingStatus> visionTrackingStatus;
}

class GimbalCtrl
{
public:
    void Init();
    void Update();
    static constexpr unsigned kDualYawFields = 47U;
    unsigned GetDualYawVofaData(float *values);
    unsigned GetTrackingVofaData(float *values);
    unsigned GetVofaData(float *values, bool full);
};

class ShooterCtrl
{
public:
    void Init();
    void Update();
    unsigned GetVofaData(float *values, bool friction);
};

enum UARTState { HAL_UART_STATE_READY, HAL_UART_STATE_BUSY_TX };
enum HALStatus { HAL_OK, HAL_ERROR, HAL_BUSY };
struct UART_HandleTypeDef
{
    UARTState gState;
};

extern UART_HandleTypeDef huart8;
uint32_t HAL_GetTick();
HALStatus HAL_UART_Transmit_DMA(UART_HandleTypeDef *port, uint8_t *data, uint16_t size);
