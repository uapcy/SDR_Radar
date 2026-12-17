#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdio.h>
#include <process.h>
#include "sockets.h"
#include "globals.h"

// --- Global State for Sockets ---
static SOCKET listener_sockets[MAX_LISTENERS];
static int listener_count = 0;

static SOCKET client_sockets[MAX_CLIENTS];
static int client_count = 0;
static CRITICAL_SECTION socket_cs;

// --- Implementation ---

void initialize_sockets(void) {
    InitializeCriticalSection(&socket_cs);
    for (int i = 0; i < MAX_CLIENTS; i++) {
        client_sockets[i] = INVALID_SOCKET;
    }
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("[SOCKETS] WSAStartup failed\n");
        exit(1);
    }
    printf("[SOCK-DBG] Sockets initialized (max_listeners=%d, max_clients=%d)\n",
           MAX_LISTENERS, MAX_CLIENTS);
    fflush(stdout);
}

void setup_listener(SOCKET *server_sock, int port) {
    if (listener_count >= MAX_LISTENERS) {
        printf("[SOCKETS] Cannot create more than %d listeners.\n", MAX_LISTENERS);
        return;
    }

    struct sockaddr_in addr;
    *server_sock = socket(AF_INET, SOCK_STREAM, 0);
    if (*server_sock == INVALID_SOCKET) {
        printf("[SOCKETS] Error: Failed to create listener socket for port %d\n", port);
        exit(1);
    }

    char reuse_addr = 1;
    setsockopt(*server_sock, SOL_SOCKET, SO_REUSEADDR, &reuse_addr, sizeof(reuse_addr));

    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons((u_short)port);

    if (bind(*server_sock, (struct sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
        printf("[SOCKETS] Error: Bind failed on port %d. Is another instance running?\n", port);
        closesocket(*server_sock);
        exit(1);
    }
    if (listen(*server_sock, 5) == SOCKET_ERROR) {
        printf("[SOCKETS] Error: Listen failed on port %d\n", port);
        closesocket(*server_sock);
        exit(1);
    }

    listener_sockets[listener_count++] = *server_sock;
    printf("[SOCKETS] Server listening on port %d\n", port);
}

void broadcast_message(const char *msg) {
    EnterCriticalSection(&socket_cs);
    for (int i = 0; i < client_count; i++) {
        SOCKET client = client_sockets[i];

        if (send(client, msg, (int)strlen(msg), 0) == SOCKET_ERROR) {
            int error_code = WSAGetLastError();
            printf("[SOCKETS] Send failed for client #%d with error code: %d. Removing from list.\n", i, error_code);

            closesocket(client);
            client_sockets[i] = client_sockets[client_count - 1];
            client_sockets[client_count - 1] = INVALID_SOCKET;
            client_count--;
            i--;
        }
    }
    LeaveCriticalSection(&socket_cs);
}

// MODIFICATION: Added implementation for the recorder sending function
void send_to_recorder(const char* json_str) {
    SOCKET sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock == INVALID_SOCKET) {
        printf("[RECORDER] Failed to create socket.\n");
        return;
    }

    struct sockaddr_in server;
    server.sin_addr.s_addr = inet_addr("127.0.0.1");
    server.sin_family = AF_INET;
    server.sin_port = htons(5054);

    if (connect(sock, (struct sockaddr*)&server, sizeof(server)) < 0) {
        printf("[RECORDER] Connection to port 5054 failed.\n");
        closesocket(sock);
        return;
    }

    if (send(sock, json_str, (int)strlen(json_str), 0) < 0) {
        printf("[RECORDER] Send failed.\n");
    } else {
        printf("[RECORDER] Successfully dispatched event data to recorder.\n");
    }

    closesocket(sock);
}


unsigned __stdcall network_thread(void *arg) {
    (void)arg;
    printf("[SOCKETS] Network thread started.\n");

    while (running) {
        fd_set read_fds;
        FD_ZERO(&read_fds);
        for(int i = 0; i < listener_count; i++) {
            FD_SET(listener_sockets[i], &read_fds);
        }

        struct timeval tv = {0, 100000};
        int activity = select(0, &read_fds, NULL, NULL, &tv);

        if (activity == SOCKET_ERROR) {
            if (!running) break;
            printf("[SOCKETS] select() error\n");
            break;
        }

        if (activity > 0) {
            for(int i = 0; i < listener_count; i++) {
                if (FD_ISSET(listener_sockets[i], &read_fds)) {
                    SOCKET new_client = accept(listener_sockets[i], NULL, NULL);
                    if (new_client != INVALID_SOCKET) {
                        EnterCriticalSection(&socket_cs);
                        if (client_count < MAX_CLIENTS) {
                            client_sockets[client_count++] = new_client;

                            struct sockaddr_in addr;
                            int len = sizeof(addr);
                            int port = 0;
                            if (getsockname(listener_sockets[i], (struct sockaddr*)&addr, &len) == 0) {
                                port = ntohs(addr.sin_port);
                            }
                            printf("[SOCKETS] New client connected on port %d. Total clients: %d\n", port, client_count);

                        } else {
                            printf("[SOCKETS] Max clients reached. Rejecting new connection.\n");
                            closesocket(new_client);
                        }
                        LeaveCriticalSection(&socket_cs);
                    }
                }
            }
        }
    }
    printf("[SOCK-DBG] Network thread exiting\n");
    fflush(stdout);
    return 0;
}

void close_all_sockets(void) {
    running = false;
    Sleep(150);
    EnterCriticalSection(&socket_cs);
    for(int i = 0; i < listener_count; i++) {
        closesocket(listener_sockets[i]);
        listener_sockets[i] = INVALID_SOCKET;
    }
    listener_count = 0;
    for (int i = 0; i < client_count; i++) {
        closesocket(client_sockets[i]);
        client_sockets[i] = INVALID_SOCKET;
    }
    client_count = 0;
    LeaveCriticalSection(&socket_cs);
    WSACleanup();
    DeleteCriticalSection(&socket_cs);
    printf("[SOCK-DBG] All sockets closed and cleaned up\n");
    fflush(stdout);
}