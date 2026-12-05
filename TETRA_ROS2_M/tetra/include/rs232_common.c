#include <stdio.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>

#include "rs232_common.h"

unsigned long mypow(int i, int j)
{
	unsigned long result = 1;
	int k;

	for(k = 0; k < j; k++)
		result *= i;

	return result;
}

void str2int(unsigned char data[], unsigned int dist[])
{
	int i, j, k, index;
	char tmp[10];

	i = j = k = index = 0;
	while(1)
	{
		if('0' <= data[i] && data[i] <= '9')
		{
			tmp[j++] = data[i];
		}
		else if(data[i] == ';' || data[i] == ETX)
		{
			for(k = 0; k < j; k++)
			{
				dist[index] += (tmp[k] - '0') * mypow(10, j - k - 1);
			}
			j = 0;
			index++;
		}
		
		if(data[i] == ETX)
		{
			break;
		}
		i++;
	}
}

int int2str(unsigned char data[], int num)
{
	int index = 0, i, j;
	unsigned char flag = 0;

	if(num < 0)
	{
		data[index++] = '-';
		num = -1 * num;
	}
	data[index] = '0';

	for(i = 9; i >= 0; i--)
	{
		j = num / mypow(10, i);
		num -= j * mypow(10, i);
		if(j > 0 || flag == 1)
		{
			data[index++] = (unsigned char)(j + '0');
			flag = 1;
		}
	}

	return index;
}

void decimal2binary(int decimal, int binary[])
{
	int i=0;

	while(decimal > 0) 
	{
        binary[i] = decimal%2;
        decimal = decimal/2;
        i++;
    }
}

unsigned char make_lrc(unsigned char data[], int num)
{
	unsigned char tmp = 0;
	int i;

	for(i = 0; i < num; i++)
		tmp ^= data[i];

	return tmp;
}

void display_error_message(unsigned char flag)
{
	switch(flag)
	{
		case FLAG_ERROR :
			printf("Protocol Error\n");
			break;
		case FLAG_FAIL :
			printf("Proccessing Fail\n");
			break;
		case FLAG_NO :
			printf("NO Proccessing\n");
			break;
		case FLAG_END :
			printf("End of Packet\n");
			break;
		case FLAG_PASS :
			printf("Pass through\n");
			break;
		case FLAG_COMPLETE :
			printf("Motion Complete\n");
			break;
		default :
			printf("Unknown Error\n");
			break;
	}
}

/* Retry interrupted reads only. Never replay motor commands after a timeout. */
static int response_byte(int fd, unsigned char *byte, int received)
{
    int ret;
    do { ret = read(fd, byte, 1); } while (ret < 0 && errno == EINTR);
    if (ret == 1) return 0;
    if (ret == 0)
        fprintf(stderr, "DS4 serial response timeout/disconnect after %d bytes; check kernel USB log\n", received);
    else
        fprintf(stderr, "DS4 serial read failed after %d bytes: errno=%d (%s)\n", received, errno, strerror(errno));
    return -1;
}

int get_response(int fd, unsigned char data[])
{
    int index = 1;
    do {
        if (response_byte(fd, data, 0) != 0) return -1;
    } while (data[0] != STX);
    do {
        if (index >= 254) {
            fprintf(stderr, "DS4 serial oversized ASCII frame\n");
            return -1;
        }
        if (response_byte(fd, &data[index], index) != 0) return -1;
    } while (data[index++] != ETX);
    if (response_byte(fd, &data[index], index) != 0) return -1;
    if (data[index] != make_lrc(&data[1], index - 1)) {
        fprintf(stderr, "DS4 serial checksum mismatch (%d bytes)\n", index + 1);
        return -1;
    }
    if (data[1] != FLAG_OK) {
        fprintf(stderr, "DS4 controller rejected command: status=0x%02x\n", data[1]);
        return -1;
    }
    return 0;
}

int get_response2(int fd, unsigned char data[])
{
    int ret;
    int read_bytes = 0;

    do {
        ret = read(fd, data, 1);

        if (ret <= 0) 
				return -1;
    } while (data[0] != STX);
	

    while (read_bytes < 19) {
        ret = read(fd, &data[1 + read_bytes], 19 - read_bytes);
        if (ret <= 0) return -1;
        read_bytes += ret;
    }

    if (data[1] != FLAG_OK)
        return -1;
    if (data[19] != make_lrc(&data[1], 18))
        return -1;

    return 0;
}