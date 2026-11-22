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

#ifndef __SERIAL_H__
#define __SERIAL_H__

#include "stdint.h"
#include <pthread.h>
#include "boost/bind.hpp"
#include "boost/function.hpp"

using namespace boost;
typedef function<void(uint8_t *data, unsigned int data_len)> serial_recv_cb;

class Serial
{
public:
    Serial();
    ~Serial();
    bool open(const char *device, int rate, int flow_ctrl, int databits,
              int stopbits, int parity, serial_recv_cb cb);
    int send(uint8_t *data, int len);
    void close(void);

private:
    bool config(int speed, int flow_ctrl, int databits, int stopbits,
                int parity);
    pthread_t recv_thread_ = 0;
    static void *serial_recv(void *p);
    volatile int running_ = 0;
    volatile bool thread_exited_ = false;
    // recv_cb_ 不显式写 `= nullptr`：boost::function 没有接受 nullptr 的构造函数
    // （试过，编译报 “expression cannot be used as a function”）。
    // 它自身的默认构造函数已经是空状态，is_empty() 为 true，无需额外初始化。
    serial_recv_cb recv_cb_;
    int fd_ = -1;
};

#endif
