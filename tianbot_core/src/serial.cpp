// BSD 3-Clause License
//
// Copyright (c) 2019, TIANBOT
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from
//    this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "serial.h"
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#define DBG_LOG_TRACE(format, ...) \
    printf(format, ##__VA_ARGS__); \
    printf("\n")
#define DBG_LOG_DEBUG(format, ...) \
    printf(format, ##__VA_ARGS__); \
    printf("\n")
#define DBG_LOG_ERROR(format, ...) \
    printf(format, ##__VA_ARGS__); \
    printf("\n")
#define DBG_LOG_WARNING(format, ...) \
    printf(format, ##__VA_ARGS__);   \
    printf("\n")

void *Serial::serial_recv(void *p)
{
    uint8_t recvbuff[1024];
    int recvlen = 0;
    fd_set rfds;
    struct timeval timeout;
    Serial *pThis = (Serial *)p;
    int ready;
    timeout.tv_sec = 1;
    timeout.tv_usec = 0;
    usleep(100000);

    while (pThis->running_)
    {
        // close() 最多等 2 秒；若线程卡在 recv_cb_ 里没及时退出，
        // close() 仍会把 fd_ 置 -1。此时 FD_SET(-1) 是未定义行为。
        if (pThis->fd_ < 0)
        {
            break;
        }
        memset(recvbuff, 0, sizeof(recvbuff));
        timeout.tv_sec = 1;
        timeout.tv_usec = 0;
        FD_ZERO(&rfds);
        FD_SET(pThis->fd_, &rfds);
        ready = select(pThis->fd_ + 1, &rfds, NULL, NULL, &timeout);
        if (ready < 0)
        {
            if (!pThis->running_)
            {
                break;   // 正常的关闭流程，不是错误
            }
            perror("select");
            break;
        }
        else if (ready == 0)
        {
            continue;
        }
        else
        {
            recvlen = read(pThis->fd_, recvbuff, sizeof(recvbuff));
            if (recvlen <= 0)
            {
                continue;
            }
            pThis->recv_cb_(recvbuff, recvlen);
        }
    }

    pThis->thread_exited_ = true;
    return NULL;
}

bool Serial::config(int speed, int flow_ctrl, int databits, int stopbits,
                    int parity)
{
    int i;
    int status;
    int speed_arr[] = {B460800, B230400, B115200, B57600, B38400, B19200, B9600};
    int name_arr[] = {460800, 230400, 115200, 57600, 38400, 19200, 9600};

    struct termios options;

    // 获取设备属性信息
    if (tcgetattr(fd_, &options) != 0)
    {
        perror("SetupSerial");
        return false;
    }

    // 设置串口输入波特率和输出波特率 /i o 入和出
    for (i = 0; i < sizeof(speed_arr) / sizeof(int); i++)
    {
        if (speed == name_arr[i])
        {
            cfsetispeed(&options, speed_arr[i]);
            cfsetospeed(&options, speed_arr[i]);
        }
    }

    // 修改控制模式，保证程序不会占用串口
    options.c_cflag |= CLOCAL;
    // 修改控制模式，使得能够从串口中读取输入数据
    options.c_cflag |= CREAD;

    // 设置数据流控制
    switch (flow_ctrl)
    {
    case 0: // 不使用流控制
        options.c_cflag &= ~CRTSCTS;
        break;
    case 1: // 使用硬件流控制
        options.c_cflag |= CRTSCTS;
        break;
    case 2: // 使用软件流控制
        // IXON/IXOFF/IXANY 属于 c_iflag，不是 c_cflag。
        // 原代码写在 c_cflag 上是错的位域：IXON(0x400) 在 c_cflag 上是 HUPCL，
        // IXOFF(0x100) 是 PARENB，IXANY(0x800) 是 CLOCAL —— 会误开挂断/校验/本地模式。
        // 本车 flow_ctrl=0 不触发此分支，但保留正确写法避免日后踩坑。
        options.c_iflag |= IXON | IXOFF | IXANY;
        break;
    default:
        fprintf(stderr, "Unsupported flow ctrl\n");
        return false;
    }
    // 设置数据位
    options.c_cflag &= ~CSIZE; // 屏蔽其他标志位
    switch (databits)
    {
    case 5:
        options.c_cflag |= CS5;
        break;
    case 6:
        options.c_cflag |= CS6;
        break;
    case 7:
        options.c_cflag |= CS7;
        break;
    case 8:
        options.c_cflag |= CS8;
        break;
    default:
        fprintf(stderr, "Unsupported data size\n");
        return false;
    }
    // 设置校验位
    switch (parity)
    {
    case 'n':
    case 'N': // 无奇偶校验位。
        options.c_cflag &= ~PARENB;
        options.c_iflag &= ~INPCK;
        break;
    case 'o':
    case 'O': // 设置为奇校验
        options.c_cflag |= (PARODD | PARENB);
        options.c_iflag |= INPCK;
        break;
    case 'e':
    case 'E': // 设置为偶校验
        options.c_cflag |= PARENB;
        options.c_cflag &= ~PARODD;
        options.c_iflag |= INPCK;
        break;
    case 's':
    case 'S': // 设置为空格
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        break;
    default:
        fprintf(stderr, "Unsupported parity\n");
        return false;
    }
    // 设置停止位
    switch (stopbits)
    {
    case 1:
        options.c_cflag &= ~CSTOPB;
        break;
    case 2:
        options.c_cflag |= CSTOPB;
        break;
    default:
        fprintf(stderr, "Unsupported stop bits\n");
        return false;
    }

    // 修改输出模式，原始数据输出
    options.c_oflag &= ~OPOST;

    // 串口必须配成完整的 raw 二进制模式。每一类位不清都会静默破坏 0xAA55 协议帧：
    //
    //   ICRNL / INLCR / IGNCR : 0x0D 与 0x0A 互相改写。
    //       这是【间歇性】BCC error 的真正根因 —— 只有数据里出现 0x0D 时才触发，
    //       所以表现为"时好时坏"，极易误判成"已经修好了"。
    //   IXON / IXOFF / IXANY  : 0x11(^Q) / 0x13(^S) 被当软件流控字符吞掉。
    //   ISTRIP                : 剥掉第 8 位，所有 >=0x80 的字节全变。
    //   PARMRK                : 奇偶错时插入 0xFF 0x00 序列。
    //   BRKINT / IGNBRK       : break 信号干扰数据流。
    //   ICANON / ECHO / ECHOE / ECHONL / ISIG / IEXTEN :
    //       行缓冲、回显、信号字符（0x03=Ctrl-C 会被吞）。
    //   OPOST                 : 输出被加工。
    //
    // 注意：glibc 的 cfmakeraw() 不清 IXOFF/IXANY，所以这里手写而非直接调用它。
    options.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL |
                         IXON | IXOFF | IXANY);
    options.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHONL | ISIG | IEXTEN);
    //(ICANON | ECHO | ECHOE);

    // 设置等待时间和最小接收字符
    options.c_cc[VTIME] = 1; /* 读取一个字符等待1*(1/10)s */
    options.c_cc[VMIN] = 1;  /* 读取字符的最少个数为1 */

    // 如果发生数据溢出，接收数据，但是不再读取
    tcflush(fd_, TCIFLUSH);

    // 激活配置 (将修改后的termios数据设置到串口中）
    if (tcsetattr(fd_, TCSANOW, &options) != 0)
    {
        perror("com set error!/n");
        return false;
    }
    return true;
}

bool Serial::open(void *cfg, recv_cb cb)
{
    int ret;
    pthread_attr_t attr;
    struct serial_cfg *pcfg = (struct serial_cfg *)cfg;
    recv_thread_ = 0;
    thread_exited_ = false;   // 复位，避免上一次的退出标志影响本次

    // 句柄检查
    if (NULL == pcfg->device || NULL == cb)
    {
        DBG_LOG_ERROR("NULL == device || NULL == recv_callback");
        return false;
    }

    recv_cb_ = cb;

    // 打开设备
    fd_ = ::open(pcfg->device, O_RDWR | O_NOCTTY);
    if (fd_ < 0)
    {
        return false;
    }

    if (flock(fd_, LOCK_EX | LOCK_NB) != 0)
    {
        DBG_LOG_ERROR("serial %s already opened", pcfg->device);
        ::close(fd_);
        goto error;
    }

    // 设定属性
    if (config(pcfg->rate, pcfg->flow_ctrl, pcfg->databits, pcfg->stopbits, pcfg->parity) == false)
    {
        goto error;
    }
    running_ = 1;

    // 创建线程，接收数据
    pthread_attr_init(&attr);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED); // 分离属性
    ret = pthread_create(&recv_thread_, &attr, serial_recv, this);
    if (0 != ret)
    {
        DBG_LOG_ERROR("serial receive thread create failed!");
        goto error;
    }

    return true;

error:
    // 线程是 DETACHED 属性创建的，pthread_join 是未定义行为，会崩溃。
    // 正确流程：置 running_=0 让线程自己退出，再关 fd。
    running_ = 0;
    if (0 != recv_thread_)
    {
        for (int i = 0; i < 200; ++i)
        {
            if (thread_exited_) break;
            usleep(10000);
        }
        recv_thread_ = 0;
    }
    if (fd_ > 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
    return false;
}

int Serial::send(uint8_t *data, int len)
{
    int sended_len = 0;

    if (fd_ <= 0)
    {
        return -1;
    }

    // 反复发送，直到全部发完
    while (sended_len != len)
    {
        int retlen = 0;
        retlen = write(fd_, data + sended_len, len - sended_len);
        if (retlen < 0)
        {
            close();
            return -1;
        }
        sended_len += retlen;
    }

    return 0;
}

void Serial::close(void)
{
    // 关闭顺序很关键，写反会导致 SIGSEGV：
    //   1) 先把 running_ 置 0，通知接收线程退出循环
    //   2) 线程是 PTHREAD_CREATE_DETACHED 创建的，不能 pthread_join
    //      （对 detached 线程 join 是未定义行为，可能直接崩溃）
    //      改为轮询等待它自己退出，最多等 ~2 秒（select 超时是 1 秒）
    //   3) 线程确认退出后再 ::close(fd_)，否则线程还在 select/read 里用
    //      一个已关闭的 fd 号，而该 fd 号可能已被别的线程复用
    running_ = 0;

    if (0 != recv_thread_)
    {
        for (int i = 0; i < 200; ++i)
        {
            if (thread_exited_)
            {
                break;
            }
            usleep(10000);   // 10 ms
        }
        recv_thread_ = 0;
    }

    if (fd_ > 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

// 必须显式初始化所有成员。
// 原代码没有构造函数，fd_ / running_ / recv_thread_ / recv_cb_ 都是未初始化的
// 垃圾值。最危险的后果：析构时 close() 里 `if (fd_ > 0) ::close(fd_)` 可能
// 关掉一个随机的文件描述符，破坏其它组件，表现为随机的 SIGSEGV。
Serial::Serial()
    : recv_thread_(0), running_(0), thread_exited_(false), recv_cb_(nullptr), fd_(-1)
{
}

Serial::~Serial(void)
{
    close();
}
