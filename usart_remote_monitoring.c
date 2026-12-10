#include "platform/init.h"
#include "platform/usart.h"
#include <stdio.h>

static const char banner_top[] =
"\033[2J\033[1;1H"
"+----------------------------------------------------------------+\r\n"
"| EEE 158: Electrical and Electronics Engineering Laboratory V   |\r\n"
"|          Academic Year 2026-2027, Semester 1                   |\r\n"
"|                                                                |\r\n"
"| Machine Problem 2                                              |\r\n"
"|                                                                |\r\n"
"| Author:  Franz Elienai S. Briones                              |\r\n"
"| Date:    18 December 2026                                      |\r\n"
"+----------------------------------------------------------------+\r\n";

// Program state data
typedef struct prog_state_type
{
	uint16_t tx_flags;
	unsigned int state_id;

	// Transmit stuff
	struct platform_ro_buf_desc tx_desc[5];
	uint16_t tx_nr_desc;
	char tx_buf[1024];
	unsigned int tx_buf_len;

	// Receiver stuff
	struct platform_usart_recv_data_type rx_info;
	char rx_buf[16];
} prog_state_t;

static void prog_loop_do_one_tx(prog_state_t *ps)
{
	if (platform_usart_cdc_tx_busy()) {
		ps->tx_flags |= 0x8000;
		return;
	}
	ps->tx_flags &= ~0x8000;
	if (ps->tx_flags == 0) {
		return;
	}

	ps->tx_nr_desc = 0;

	if ((ps->tx_flags & 0x0001) != 0) {
		ps->tx_flags &= ~0x0001;

		ps->tx_buf_len = snprintf(
			ps->tx_buf, sizeof(ps->tx_buf),
			"%s",
			banner_top
		);

		ps->tx_desc[ps->tx_nr_desc].buf = ps->tx_buf;
		ps->tx_desc[ps->tx_nr_desc].len = ps->tx_buf_len;
		ps->tx_nr_desc += 1;
	}

	if (ps->tx_nr_desc > 0) {
		platform_usart_cdc_send_async(&ps->tx_desc[0], ps->tx_nr_desc);
		ps->tx_flags |= 0x8000;
	}
}

static void prog_loop_do_one_rx(prog_state_t *ps)
{
	switch (ps->state_id) {
	case 0:
		if (platform_usart_cdc_recv_async(ps->rx_buf, sizeof(ps->rx_buf))) {
			ps->state_id += 1;
		}
		break;
	case 1:
		if (platform_usart_cdc_recv_get(&ps->rx_info)) {
			ps->state_id += 1;
		} else {
			break;
		}
	case 2:
		if ((ps->tx_flags & 0x8000) != 0) {
			break;
		}

		if (ps->rx_info.len > 0) {
			char c = ps->rx_info.buf[0];

			// Refresh: <Ctrl>+E
			if (c == 0x05) {
				ps->tx_flags |= 0x0001;
			}
		}

		ps->state_id = 0;
		break;
	default:
		platform_do_sys_reset();
	}
}