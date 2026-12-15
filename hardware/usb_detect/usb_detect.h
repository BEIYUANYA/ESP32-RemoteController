#ifndef USB_DETECT_H
#define USB_DETECT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* USB VBUS 检测初始化：配置 GPIO17 为输入 */
void usb_detect_init(void);

/* 复位 ATM3063 双向可控硅（关键！每次读状态前必须先调用） */
void usb_detect_reset_thyristor(void);

/* 返回 USB 是否插入（VBUS 5V 是否存在），内部已自动复位可控硅 + 3 次采样防抖 */
bool usb_detect_is_plugged(void);

/* 返回原始 GPIO 电平（未复位可控硅、未防抖，调试用） */
int usb_detect_raw(void);

/* 诊断：分别用悬空/上拉/下拉读 GPIO17，并打印输出使能位 */
void usb_detect_debug(void);

#ifdef __cplusplus
}
#endif

#endif /* USB_DETECT_H */
