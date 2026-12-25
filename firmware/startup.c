/* 启动代码：中断向量表 + 复位入口（清 BSS、初始化 DATA、跳转 main） */
#include <stdint.h>

extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern int main(void);

void Reset_Handler(void);
void Default_Handler(void) { for (;;); }
void USART1_IRQHandler(void);

/* 中断向量表：第 0 项栈顶，第 1 项复位入口，第 16+37 项 USART1 中断，其余死循环 */
__attribute__((section(".isr_vector"), used))
const void * const vectors[] = {
    &_estack, Reset_Handler, Default_Handler, Default_Handler,
    Default_Handler, Default_Handler, Default_Handler, 0, 0, 0, 0,
    Default_Handler, Default_Handler, 0, Default_Handler, Default_Handler,
    [53] = USART1_IRQHandler,                          /* IRQ37 USART1 = 16+37 */
};

/* 复位入口：拷贝 DATA 段、清零 BSS 段，然后进入 main */
void Reset_Handler(void)
{
    uint32_t *s = &_sidata, *d = &_sdata;
    while (d < &_edata) *d++ = *s++;
    for (d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    for (;;);
}
