#ifndef ATOM_USB_CONTROL_H_
#define ATOM_USB_CONTROL_H_

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <atomic>
#include <string>

class AtomUsbControl {
public:
    AtomUsbControl();
    ~AtomUsbControl();

    bool Start();
    void Stop();

private:
    TaskHandle_t task_handle_ = nullptr;
    std::atomic<bool> running_{false};
    std::string line_buffer_;

    static void TaskEntry(void* arg);
    void TaskLoop();
    void HandleLine(const std::string& line);
    void HandlePermission(const std::string& nonce, const std::string& message);
    void WriteLine(const std::string& line);
};

#endif  // ATOM_USB_CONTROL_H_
