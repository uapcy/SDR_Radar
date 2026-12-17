#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <process.h>
#include <stdio.h>

#include "globals.h"
#include "kraken_network_manager.h"


unsigned __stdcall RunKrakenNetworkClient(void *arg) {
    UNREFERENCED_PARAMETER(arg);
    unsigned char network_buffer[MAX_SAMPLES * (MAX_DEVICES * 2) * 2];
    bool first_block = true;
    unsigned long long total_bytes = 0;
    unsigned long recv_calls = 0;

    while (running) {
        SOCKET sock = INVALID_SOCKET;
        struct sockaddr_in serv_addr;

        printf("[KRAKEN] Attempting to connect to DAQ service on %s:%d...\n", kraken_host, kraken_port);

        if ((sock = socket(AF_INET, SOCK_STREAM, 0)) == INVALID_SOCKET) {
            printf("[KRAKEN] Error: Socket creation failed with error: %d\n", WSAGetLastError());
            Sleep(3000);
            continue;
        }

        serv_addr.sin_family = AF_INET;
        serv_addr.sin_port = htons(kraken_port);
        inet_pton(AF_INET, kraken_host, &serv_addr.sin_addr);

        if (connect(sock, (struct sockaddr*)&serv_addr, sizeof(serv_addr)) < 0) {
            printf("[KRAKEN] Error: Connection failed. Is the KrakenSDR DAQ service running?\n");
            closesocket(sock);
            Sleep(3000);
            continue;
        }

        printf("[KRAKEN] Successfully connected to DAQ service.\n");
        first_block = true;
        total_bytes = 0;
        recv_calls = 0;

        while (running) {
            int bytes_read = recv(sock, (char*)network_buffer, sizeof(network_buffer), 0);

            if (bytes_read <= 0) {
                printf("[KRAKEN] Disconnected from DAQ service. Reconnecting...\n");
                break;
            }

            total_bytes += (unsigned long long)bytes_read;
            recv_calls++;
            if (recv_calls % 50 == 0) {
                printf("[KRAKEN-RX] recv #%lu: bytes_read=%d, total_bytes=%llu\n",
                       recv_calls, bytes_read, total_bytes);
            }

            int num_channels = cfg.antenna_array.num_antennas;
            int num_samples_per_channel = bytes_read / (num_channels * 2);

            EnterCriticalSection(&cs);

            for (int ch = 0; ch < num_channels; ch++) {
                for (int i = 0; i < num_samples_per_channel && i < MAX_SAMPLES; i++) {
                    int interleaved_index = (i * num_channels + ch) * 2;
                    xi_all[ch][i] = (short)(((int)network_buffer[interleaved_index] - 127) << 8);
                    xq_all[ch][i] = (short)(((int)network_buffer[interleaved_index + 1] - 127) << 8);
                }
                seen[ch] = 1;
            }
            if (first_block && num_channels > 0) {
                printf("[DEBUG-DATA] First 5 I/Q samples for Channel 1:\n");
                for (int i=0; i < 5; i++) {
                    printf("[DEBUG-DATA] I: %6d, Q: %6d\n", xi_all[1][i], xq_all[1][i]);
                }
    
                // ADD THIS DEBUG FOR ALL CHANNELS
                printf("[DEBUG] Channel 0 first I: %d, Q: %d\n", xi_all[0][0], xq_all[0][0]);
                printf("[DEBUG] Channel 1 first I: %d, Q: %d\n", xi_all[1][0], xq_all[1][0]);
                printf("[DEBUG] Channel 2 first I: %d, Q: %d\n", xi_all[2][0], xq_all[2][0]);
                printf("[DEBUG] Channel 3 first I: %d, Q: %d\n", xi_all[3][0], xq_all[3][0]);
                printf("[DEBUG] Channel 4 first I: %d, Q: %d\n", xi_all[4][0], xq_all[4][0]);
    
                first_block = false;
            }
           

            // --- END DEBUG PRINT ---

            LeaveCriticalSection(&cs);
        }

        closesocket(sock);
    }
    printf("[KRAKEN] Network client thread exiting.\n");
    return 0;
}