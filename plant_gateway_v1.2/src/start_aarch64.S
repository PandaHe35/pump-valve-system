/* ============================================================================
 *  start_aarch64.S —— 目标机 glibc 启动文件残缺时的 _start 兜底
 *
 *  仅在  make NOCTR=1  时参与编译（见 Makefile），正常工具链不要用。
 *
 *  背景：部分 Buildroot 镜像裁剪时把 /usr/lib/crt1.o 的符号表也 strip 掉了，
 *        链接出现
 *            ld: warning: cannot find entry symbol _start; defaulting to 0x...
 *        编出来的程序入口是猜的，main 返回后不退出，而是跳回开头反复执行。
 *        实测：连  int main(void){return 0;}  都会挂住（timeout 2s 被 kill），
 *        网关则表现为反复打印启动横幅、日志文件疯长。
 *
 *  做法：不链接 crt1.o（-nostartfiles），自己提供 _start，
 *        按 aarch64 glibc 的调用约定调 __libc_start_main，之后由 glibc 接管
 *        TLS、pthread、stdio、atexit 等初始化，行为与正常启动一致。
 *
 *  代价：.init_array / .fini_array 里的构造函数不再自动执行。
 *        本工程没有 C++ 全局对象、没有 __attribute__((constructor))，
 *        也没有依赖构造函数的库，所以不受影响；但以后若引入这类依赖，
 *        必须改回正常工具链，或在此处显式调用。
 *
 *  验证（目标机）：
 *      gcc -nostartfiles /tmp/hello.c src/start_aarch64.S -o /tmp/hello
 *      /tmp/hello; echo $?     # 必须是 0
 * ========================================================================== */

    .text
    .globl  _start
    .type   _start,%function
    .balign 16

/* int __libc_start_main(int (*main)(int,char**,char**), int argc, char **argv,
 *                       void (*init)(void), void (*fini)(void),
 *                       void (*rtld_fini)(void), void *stack_end);
 * aarch64 走 x0..x6 七个寄存器。 */
_start:
    mov     x29, #0                 /* 清帧指针，便于回溯到最外层 */
    mov     x30, #0                 /* 清返回地址：本函数不应返回 */
    mov     x6, sp                  /* stack_end */

    ldr     x1, [sp]                /* argc */
    add     x2, sp, #8              /* argv */

    adrp    x0, main                /* main（非 PIE，可用 adrp/add 取址） */
    add     x0, x0, :lo12:main

    mov     x3, #0                  /* init      = NULL：跳过 .init_array */
    mov     x4, #0                  /* fini      = NULL：跳过 .fini_array */
    mov     x5, #0                  /* rtld_fini = NULL */

    bl      __libc_start_main

    /* __libc_start_main 正常不返回；万一返回也不能落到非法地址 */
    bl      abort

    .size   _start, .-_start

    .section .note.GNU-stack,"",%progbits
