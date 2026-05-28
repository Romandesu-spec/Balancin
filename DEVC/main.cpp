#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#include <conio.h> 

#pragma comment(lib, "ws2_32.lib")  // Link Winsock library

// Parameters
#define IP_ADDRESS "192.168.4.1"
#define PORT 4545
#define pi_     3.141593
#define pi_s2   1.570796
#define Ts      0.01
#define R       0.034
#define omegaM  20.0
#define alphaM  1.4
#define tauM    0.3 // Maximum torque on the wheel [Nm]
#define uM      10.5

uint8_t flagcom = 0, flagfile = 0;
uint8_t vdg, vg, thetag, alphag, omegalg, omegarg, ulg, urg;
// Auxiliary variables
float t = 0, omegar = 0, omegal = 0;
float ur = 0, ul = 0;
float v = 0, theta = 0;
float alpha = 0, vd;
float mv = (2 * omegaM * R) / 255.0, mtheta = (2 * 0.3) / 255.0;
float malpha = (2 * alphaM) / 255.0, momega = (2 * omegaM) / 255.0, mu = (2 * uM) / 255.0;

float Vd = 0.15;

float k1 = 0.07; 
float k2 = 1.55;
float k3 = 1.28;
float k4 = 3.831;


float kp = 0.07;
float kv = 0.0055;


float Ts1 = 0.01;

void send_start(SOCKET s, float k1, float k2, float k3, float k4, float kp, float kv, float Ts1, float Vd) {
    uint8_t packet[33];
    packet[0] = 0xAA;
    float* fptr = (float*)&packet[1];
    fptr[0] = k1;
    fptr[1] = k2;
    fptr[2] = k3;
    fptr[3] = k4;
    fptr[4] = kp;
    fptr[5] = kv;
    fptr[6] = Ts1;
    fptr[7] = 0.062;
    send(s, (char*)packet, sizeof(packet), 0);
}

void send_stop(SOCKET s) {
    uint8_t stop = 0xAB;
    send(s, (char*)&stop, sizeof(stop), 0);
}

int main() {
    WSADATA wsa;
    SOCKET s;
    struct sockaddr_in server;
    FILE *fp;

    if ((fp = fopen("datos.txt", "w+")) == NULL) {
        printf("Cannot open file.\n");
        exit(1);
    }

    // Initialize Winsock
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        printf("Winsock initialization failed. Error Code: %d\n", WSAGetLastError());
        return 1;
    }

    // Create a socket
    if ((s = socket(AF_INET, SOCK_STREAM, 0)) == INVALID_SOCKET) {
        printf("Socket creation failed. Error Code: %d\n", WSAGetLastError());
        WSACleanup();
        return 1;
    }

    // Setup the server address and port
    server.sin_addr.s_addr = inet_addr(IP_ADDRESS);
    server.sin_family = AF_INET;
    server.sin_port = htons(PORT);
    

    // Connect to the server
    if (connect(s, (struct sockaddr *)&server, sizeof(server)) < 0) {
        printf("Connection to server failed. Error Code: %d\n", WSAGetLastError());
        closesocket(s);
        WSACleanup();
        return 1;
    }else{
    	printf("Connected successfully");
	}

    send_start(s, k1, k2, k3, k4, kp, kv, Ts1, Vd);
    printf("Comando START enviado.\n");

   

    float datos[8]; // vd, v, theta, alpha, omegaL, uL, omegaR, uR

    while (true) {

        if (_kbhit()) {
            char tecla = _getch();
            if (tecla == 'p' || tecla == 'P') {
                send_stop(s);
                printf("Comando STOP enviado.\n");
            }
        }

        int bytes_received = recv(s, (char*)datos, sizeof(datos), 0);
        if (bytes_received <= 0) {
            perror("Connection lost or error receiving data");
            fclose(fp);
            closesocket(s);
            WSACleanup();
            return 1;
        }
        // datos[0]=vd, datos[1]=v, datos[2]=theta, datos[3]=alpha, datos[4]=omegaL, datos[5]=uL, datos[6]=omegaR, datos[7]=uR

        printf("%.2f\t%.2f\t%.2f\n", t, datos[3], datos[2]); // t, alpha, theta

		if(t != 0.0)
        fprintf(fp, "%.2f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\n",
                t-0.01, datos[3], datos[2], datos[1]*1.072 + 0.10, datos[0]*0.15/0.06, datos[4], datos[6], datos[5], datos[7]);

        t += Ts;
    }

    fclose(fp);
    closesocket(s);
    WSACleanup();
    return 0;
}



