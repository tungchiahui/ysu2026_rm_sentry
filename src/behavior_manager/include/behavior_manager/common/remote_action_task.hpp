#pragma once

#include <chrono>

// 入口只负责发现服务和等待收尾，具体的目标、反馈和取消逻辑由各叶子处理。
class RemoteActionTask
{
public:
    virtual ~RemoteActionTask() = default;

    virtual bool waitForServer(std::chrono::seconds timeout) = 0;
    virtual bool isTaskFinished() const = 0;
};
