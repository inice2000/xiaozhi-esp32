#ifndef ATOM_CONTROL_SERVER_H_
#define ATOM_CONTROL_SERVER_H_

#include <esp_http_server.h>

class AtomControlServer {
public:
    AtomControlServer();
    ~AtomControlServer();

    bool Start(int port = 8788);
    void Stop();

private:
    httpd_handle_t server_handle_ = nullptr;

    static AtomControlServer* instance_;

    static esp_err_t StateHandler(httpd_req_t* req);
    static esp_err_t ModeHandler(httpd_req_t* req);
    static esp_err_t NotifyHandler(httpd_req_t* req);
    static esp_err_t PermissionHandler(httpd_req_t* req);
    static esp_err_t SayHandler(httpd_req_t* req);
    static esp_err_t FaceHandler(httpd_req_t* req);
};

#endif  // ATOM_CONTROL_SERVER_H_
