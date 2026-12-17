#ifndef SOCKETS_H
#define SOCKETS_H

#include <winsock2.h>
#define MAX_LISTENERS 5 
#define MAX_CLIENTS 10 // Maximum number of simultaneous Python clients

// --- Public Function Prototypes ---

void initialize_sockets(void);
void setup_listener(SOCKET *server_sock, int port);
unsigned __stdcall network_thread(void *arg);
void broadcast_message(const char *msg); 
void close_all_sockets(void);

// MODIFICATION: Added declaration for the recorder sending function
void send_to_recorder(const char* json_str);

#endif // SOCKETS_H