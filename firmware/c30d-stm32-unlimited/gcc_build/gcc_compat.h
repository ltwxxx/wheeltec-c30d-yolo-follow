/* GCC compatibility shims for the Keil MDK (ARMCC 5) C30D firmware */
#ifndef BTF_GCC_COMPAT_H
#define BTF_GCC_COMPAT_H
#ifndef __weak
#define __weak __attribute__((weak))
#endif
#ifndef __packed
#define __packed __attribute__((packed))
#endif
#ifndef __align
#define __align(x) __attribute__((aligned(x)))
#endif
#ifndef __nop
#define __nop() __NOP()
#endif
#endif
