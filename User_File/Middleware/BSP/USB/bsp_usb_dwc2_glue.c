#include "main.h"
#include "bsp_generated.h"

#include <stdbool.h>
#include <string.h>

// CherryUSB 的参数头使用 bool。
#include "usb_dwc2_param.h"

void BSP_USB_FillDwc2FifoParams(struct dwc2_user_params *params);

void usb_dc_low_level_init(uint8_t busid)
{
    (void) busid;
    RCC_PeriphCLKInitTypeDef clock = {0};
    clock.PeriphClockSelection = RCC_PERIPHCLK_USB;
    clock.UsbClockSelection = BSP_USB_CLOCK;
    if (HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK)
    {
        Error_Handler();
    }

#if BSP_USB_CLOCK == RCC_USBCLKSOURCE_HSI48
    // HSI48 裸跑温漂超出 USB FS ±0.25% 要求；启用 CRS 跟踪 USB1_OTG_HS SOF 自动校频。
    __HAL_RCC_CRS_CLK_ENABLE();
    RCC_CRSInitTypeDef crs = {0};
    crs.Prescaler = RCC_CRS_SYNC_DIV1;
    crs.Source = RCC_CRS_SYNC_SOURCE_USB1;
    crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue = RCC_CRS_RELOADVALUE_DEFAULT;
    crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
    HAL_RCCEx_CRSConfig(&crs);

#endif
    HAL_PWREx_EnableUSBVoltageDetector();
    __HAL_RCC_USB_OTG_HS_CLK_ENABLE();
    __HAL_RCC_USB1_OTG_HS_FORCE_RESET();
    __HAL_RCC_USB1_OTG_HS_RELEASE_RESET();

    HAL_NVIC_ClearPendingIRQ(OTG_HS_IRQn);
    HAL_NVIC_SetPriority(OTG_HS_IRQn, BSP_USB_PRIORITY, BSP_USB_SUBPRIORITY);
    HAL_NVIC_EnableIRQ(OTG_HS_IRQn);
}

void usb_dc_low_level_deinit(uint8_t busid)
{
    (void) busid;
    HAL_NVIC_DisableIRQ(OTG_HS_IRQn);
    __HAL_RCC_USB_OTG_HS_CLK_DISABLE();
#if BSP_USB_CLOCK == RCC_USBCLKSOURCE_HSI48
    if (__HAL_RCC_CRS_IS_CLK_ENABLED())
    {
        CLEAR_BIT(CRS->CR, CRS_CR_AUTOTRIMEN | CRS_CR_CEN);
        __HAL_RCC_CRS_CLK_DISABLE();
    }
#endif
}

void dwc2_get_user_params(uint32_t reg_base, struct dwc2_user_params *params)
{
    (void) reg_base;
    memset(params, 0, sizeof(*params));
    params->phy_type = DWC2_PHY_TYPE_PARAM_FS;
    params->device_dma_enable = false;
    params->device_dma_desc_enable = false;
    params->device_gccfg = USB_OTG_GCCFG_PWRDWN;
    params->b_session_valid_override = true;
    BSP_USB_FillDwc2FifoParams(params);
}

void usbd_dwc2_delay_ms(uint8_t ms)
{
    HAL_Delay(ms);
}

uint32_t usbd_dwc2_get_system_clock(void)
{
    return SystemCoreClock;
}

void BSP_USB_DWC2_UseEmbeddedFs(void)
{
    USB_OTG_DeviceTypeDef *device =
        (USB_OTG_DeviceTypeDef *) (USB_OTG_HS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
    if ((device->DCFG & USB_OTG_DCFG_DSPD) == USB_OTG_SPEED_FULL)
    {
        return;
    }

    // CherryUSB 根据 ULPI 能力选择 DSPD；H723 的内置 48 MHz PHY 要求 DSPD=0b11。
    SET_BIT(device->DCTL, USB_OTG_DCTL_SDIS);
    MODIFY_REG(device->DCFG, USB_OTG_DCFG_DSPD, USB_OTG_SPEED_FULL);
    CLEAR_BIT(device->DCTL, USB_OTG_DCTL_SDIS);
}
