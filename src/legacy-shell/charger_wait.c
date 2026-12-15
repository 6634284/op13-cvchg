/* ============================================================================
 * charger_wait.c — 零轮询阻塞等待「USB 已插电」
 *
 * 单一职责、无参数：
 *      charger_wait                  # 前台阻塞，直到
 *                                    # /sys/class/power_supply/usb/online == 1
 *      echo $?                       # 0=已插电  2/3/4/5=明确错误
 *
 * 调用方（service.sh）用法：
 *      while :; do
 *          charger_wait || break     # 阻塞到插电（未插电时本进程 0% CPU）
 *          cvchg.sh                  # 插电后才跑；拔线时 cvchg.sh 自行退出
 *      done
 *  拔线判定由 shell 负责（shell 自己读 online），本工具不参与。
 *
 * ---------------------------------------------------------------------------
 * 为什么「零轮询」
 *   1) socket(AF_NETLINK, SOCK_DGRAM, NETLINK_KOBJECT_UEVENT)
 *   2) 设置 SO_RCVBUF（256KB）并 bind 到 nl_groups = 1（内核 uevent 广播组）
 *   3) 此后唯一的阻塞点是 recvfrom()（校验 src.nl_pid == 0 为内核源）。内核在
 *      没有事件时把进程挂到 netlink 等待队列（TASK_INTERRUPTIBLE），0% CPU。
 *
 * 为什么「不漏事件」（竞态消除）
 *   先 bind，再复核 sysfs。若 bind 之后 online 发生变化，内核必然向该组播组
 *   广播一条 SUBSYSTEM=power_supply 的 uevent。因此当复核结果为「未达标」时，
 *   进程一定已经处于「正在收」的状态，事件不可能丢。
 *
 * 为什么「被唤醒也不会误退出」
 *   uevent 只是「去读一次 sysfs」的提示，不承载状态。退出条件永远是
 *   「重新读 sysfs 且值 == 目标值」。所以任何无关的 power_supply uevent
 *   （battery/wireless/ucsi 等）都不会造成误退出。
 *
 * 无 libc：裸 svc #0 + 静态链接 + 自定义入口 _start（-nostdlib -Wl,-e,_start）。
 *
 * 编译（宿主机已验证可产出设备可跑的静态 aarch64 二进制）：
 *   clang --target=aarch64-linux-android -fuse-ld=lld -nostdlib -static -Os \
 *         -fno-stack-protector -Wl,-e,_start -o charger_wait charger_wait.c
 *
 * 可选编译期开关（仅用于自测，正式产物一律用默认值）：
 *   -DCW_TARGET=0            等待 online==0（拔线方向；自测用）
 *   -DCW_DEBUG=1             把每条 power_supply uevent 打到 stderr（自测用）
 *   -DCW_ONLINE_PATH='"..."' 覆盖 sysfs 路径（自测错误码用）
 *
 * 退出码：
 *   0  online == 目标值
 *   2  socket() 失败
 *   3  bind() 失败
 *   4  ONLINE_PATH 打不开（不存在 / 权限不足）或读取内容非法
 *   5  recvfrom() 连续 CW_MAX_ERRS 次错误
 * ==========================================================================*/

/* ------------------------------------------------------------------ syscall */
/* aarch64 Linux：x8=系统调用号，x0..x5=参数，返回值 x0（负值 = -errno）。 */
static long sc(long n, long a, long b, long c, long d, long e, long f) {
    register long x0 asm("x0") = a, x1 asm("x1") = b, x2 asm("x2") = c;
    register long x3 asm("x3") = d, x4 asm("x4") = e, x5 asm("x5") = f, x8 asm("x8") = n;
    asm volatile("svc #0" : "+r"(x0)
                 : "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5), "r"(x8)
                 : "memory", "cc");
    return x0;
}

#define SYS_openat     56
#define SYS_close      57
#define SYS_read       63
#define SYS_write      64
#define SYS_exit       93
#define SYS_socket     198
#define SYS_bind       200
#define SYS_recvfrom   207
#define SYS_setsockopt 208

#define AT_FDCWD   (-100)
#define O_RDONLY   0

#define AF_NETLINK        16
#define SOCK_DGRAM        2
#define NL_KOBJECT_UEVENT 15
#define NL_GROUP_KERNEL   1
#define SOL_SOCKET        1
#define SO_RCVBUF         8

/* -errno 常量 */
#define EINTR    4
#define ENOBUFS  105

#define CW_RCVBUF_SZ (256 * 1024)
#define CW_MAX_ERRS  64

/* ------------------------------------------------------------ 编译期开关 */
#ifndef CW_TARGET
#define CW_TARGET 1
#endif
#ifndef CW_DEBUG
#define CW_DEBUG 0
#endif
#ifndef CW_ONLINE_PATH
#define CW_ONLINE_PATH "/sys/class/power_supply/usb/online"
#endif

static const char ONLINE_PATH[] = CW_ONLINE_PATH;
static const char SUBSYS_KEY[]  = "SUBSYSTEM=power_supply";

/* ---------------------------------------------------------------- 小工具 */
static long slen(const char *s) { long n = 0; while (s[n]) n++; return n; }

static void swrite(const char *s, long n) {
    if (n > 0) sc(SYS_write, 2, (long)s, n, 0, 0, 0);
}
static void say(const char *s) { swrite(s, slen(s)); }
#if CW_DEBUG
static void sayc(char c) { sc(SYS_write, 2, (long)&c, 1, 0, 0, 0); }
#endif

static void __attribute__((noreturn)) die(long code) {
    sc(SYS_exit, code, 0, 0, 0, 0, 0);
    for (;;) { }                 /* 不可达，防止编译器生成 ret */
}

/* --------------------------------------------------------- 读 online 状态 */
/* 返回 1 / 0；-1 = 打不开、读失败或内容非 '0'/'1'。对 -EINTR 自动重试。 */
static int read_online(void) {
    long fd, n;
    char b[8];

    do {
        fd = sc(SYS_openat, AT_FDCWD, (long)ONLINE_PATH, O_RDONLY, 0, 0, 0);
    } while (fd == -EINTR);
    if (fd < 0) return -1;

    do {
        n = sc(SYS_read, fd, (long)b, 7, 0, 0, 0);
    } while (n == -EINTR);
    sc(SYS_close, fd, 0, 0, 0, 0, 0);

    if (n <= 0) return -1;
    if (n >= 2 && b[1] != '\n' && b[1] != '\r' && b[1] != '\0')
        return -1;
    if (b[0] == '1') return 1;
    if (b[0] == '0') return 0;
    return -1;
}

struct sockaddr_nl {
    unsigned short nl_family;
    unsigned short nl_pad;
    unsigned int   nl_pid;
    unsigned int   nl_groups;
};

static char ubuf[16384];

/* ------------------------------------------- 判断这条 uevent 是否 power_supply */
/* 本机 Linux 6.6 NETLINK_KOBJECT_UEVENT datagram 载荷为以 NUL 分隔的 "KEY=VALUE"
 * 环境变量串（无 nlmsghdr，首串形如 "change@/devices/..."）。
 * 从偏移 0 开始按 NUL 扫描（严格限制在 [0, n) 内），遇到 SUBSYSTEM=power_supply 即命中。 */
static int uevent_is_power_supply(const char *buf, long n, const char **first, long *first_len) {
    long i = 0;
    *first = 0; *first_len = 0;
    while (i < n) {
        long l = 0;
        while (i + l < n && buf[i + l]) l++;
        if (l == 0) { i++; continue; }               /* 连续 NUL：跳过 */
        if (*first == 0) { *first = buf + i; *first_len = l; }
        if (l == (long)(sizeof(SUBSYS_KEY) - 1)) {
            long k = 0;
            while (k < l && buf[i + k] == SUBSYS_KEY[k]) k++;
            if (k == l) return 1;
        }
        i += l + 1;
    }
    return 0;
}

#if CW_DEBUG
static void dbg(const char *tag, const char *s, long n) {
    say("charger_wait[dbg]: ");
    say(tag);
    if (s) { say(" "); swrite(s, n); }
    say("\n");
}
#endif

/* ----------------------------------------------------------------- 入口 */
/* 不读 sp、不解析 argc/argv：内核直接跳至 _start，规避编译器序言调整 sp 导致的栈偏移问题。 */
void _start(void) {
    long fd = sc(SYS_socket, AF_NETLINK, SOCK_DGRAM, NL_KOBJECT_UEVENT, 0, 0, 0);
    if (fd < 0) { say("charger_wait: socket(AF_NETLINK) failed\n"); die(2); }

    /* 调大接收缓冲以降低事件突发时 ENOBUFS 概率（非致命，失败时沿用内核默认值） */
    int rcvbuf = CW_RCVBUF_SZ;
    sc(SYS_setsockopt, fd, SOL_SOCKET, SO_RCVBUF, (long)&rcvbuf, (long)sizeof(rcvbuf), 0);

    struct sockaddr_nl sa;
    sa.nl_family = AF_NETLINK;
    sa.nl_pad    = 0;
    sa.nl_pid    = 0;                       /* 0 = 让内核分配端口号 */
    sa.nl_groups = NL_GROUP_KERNEL;         /* 组 1 = 内核 uevent 广播组 */
    if (sc(SYS_bind, fd, (long)&sa, (long)sizeof(sa), 0, 0, 0) < 0) {
        say("charger_wait: bind(netlink, group=1) failed\n"); die(3);
    }

    /* 关键顺序：bind 之后再复核 sysfs，确保不漏边沿事件 */
    int cur = read_online();
    if (cur < 0) {
        say("charger_wait: cannot read ");
        say(ONLINE_PATH);
        say("\n");
        die(4);
    }
#if CW_DEBUG
    {
        say("charger_wait[dbg]: bound, initial online=");
        sayc(cur == 1 ? '1' : '0');
        say("\n");
    }
#endif
    if (cur == CW_TARGET) die(0);

    long errs = 0;
    for (;;) {
        struct sockaddr_nl src;
        unsigned int srclen = (unsigned int)sizeof(src);
        src.nl_family = 0;
        src.nl_pad    = 0;
        src.nl_pid    = 1;                  /* 非 0 初值，确保内核填充后校验可靠 */
        src.nl_groups = 0;

        long n = sc(SYS_recvfrom, fd, (long)ubuf, (long)sizeof(ubuf), 0,
                    (long)&src, (long)&srclen);
        if (n < 0) {
            if (n == -EINTR) continue;
            if (n == -ENOBUFS) {
                errs = 0;                   /* 缓冲溢出属可恢复瞬态，复核 sysfs 防漏事件 */
                int v = read_online();
                if (v < 0) { say("charger_wait: online unreadable after ENOBUFS\n"); die(4); }
                if (v == CW_TARGET) die(0);
                continue;
            }
            /* 包含 -EAGAIN 在内的其余异常均计入 errs，防止意外非阻塞忙等 */
            if (++errs >= CW_MAX_ERRS) {
                say("charger_wait: recvfrom() fatal error\n");
                die(5);
            }
            continue;
        }
        errs = 0;
        if (n == 0) continue;

        /* 仅接受来自内核（nl_pid == 0）的合法 AF_NETLINK 报文 */
        if (srclen < (unsigned int)sizeof(src) ||
            src.nl_family != AF_NETLINK ||
            src.nl_pid != 0)
            continue;

        const char *first = 0; long flen = 0;
        int hit = uevent_is_power_supply(ubuf, n, &first, &flen);
        if (!hit) {
#if CW_DEBUG
            dbg("ignore (not power_supply):", first, flen);
#endif
            continue;
        }

        int v = read_online();              /* 以 sysfs 为准，uevent 只是提示 */
        if (v < 0) { say("charger_wait: online unreadable after uevent\n"); die(4); }
#if CW_DEBUG
        dbg("power_supply uevent ->", first, flen);
        {
            say("charger_wait[dbg]: online=");
            sayc(v == 1 ? '1' : '0');
            say("\n");
        }
#endif
        if (v == CW_TARGET) die(0);
    }
}
