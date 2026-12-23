`timescale 1ns/1ps

// Endpoint demultiplexer for the shared full-speed receiver.
//
// usb_fs_rx decodes every packet on the bus into one common payload bus.  This
// block tags the completed packet with the endpoint it belongs to and produces
// a separate one-cycle rx_end pulse for endpoint 0 and for the CDC endpoints.
//
// Token packets carry their own address/endpoint.  DATA and handshake packets
// belong to the endpoint of the most recent token, so the target is latched at
// the token and reused.  Packets for other device addresses are passed to the
// endpoint-0 engine, which ignores them exactly as before.
module usb_ep_demux #(
    parameter integer MAX_BYTES = 66
) (
    input  wire                    clk,
    input  wire                    reset_n,
    input  wire                    bus_reset,
    input  wire [6:0]              dev_addr,
    input  wire [7:0]              rx_pid,
    input  wire [MAX_BYTES*8-1:0]  rx_data,
    input  wire                    rx_end,
    output reg                     ep0_end,
    output reg                     cdc_end
);
    localparam [3:0] PID_OUT   = 4'h1, PID_IN  = 4'h9, PID_SOF = 4'h5,
                     PID_SETUP = 4'hd;
    localparam [3:0] PID_DATA0 = 4'h3, PID_DATA1 = 4'hb,
                     PID_DATA2 = 4'h7, PID_MDATA = 4'hf;

    reg [3:0] last_ep;
    reg       last_valid;

    wire [3:0] pid_n = rx_pid[3:0];

    wire is_token = (pid_n == PID_OUT) || (pid_n == PID_IN) ||
                    (pid_n == PID_SOF) || (pid_n == PID_SETUP);

    wire [7:0] tok_lo   = rx_data[7:0];
    wire [7:0] tok_hi   = rx_data[15:8];
    wire [6:0] tok_addr = tok_lo[6:0];
    wire [3:0] tok_ep   = {tok_hi[2:0], tok_lo[7]};

    always @(posedge clk) begin
        ep0_end <= 1'b0;
        cdc_end <= 1'b0;

        if (!reset_n || bus_reset) begin
            last_ep    <= 4'd0;
            last_valid <= 1'b0;
        end else if (rx_end) begin
            if (is_token && pid_n != PID_SOF) begin
                last_ep    <= tok_ep;
                last_valid <= (tok_addr == dev_addr);
                if (tok_addr == dev_addr && tok_ep != 4'd0)
                    cdc_end <= 1'b1;
                else
                    ep0_end <= 1'b1;
            end else if (is_token) begin
                // SOF has no endpoint field; no endpoint engine acts on it.
                ep0_end <= 1'b1;
            end else begin
                // DATA / handshake: follow the last token.
                if (last_valid && last_ep != 4'd0)
                    cdc_end <= 1'b1;
                else
                    ep0_end <= 1'b1;
            end
        end
    end
endmodule
