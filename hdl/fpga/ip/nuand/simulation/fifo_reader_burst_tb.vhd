-- Copyright (c) 2026 Nuand LLC
--
-- Permission is hereby granted, free of charge, to any person obtaining a copy
-- of this software and associated documentation files (the "Software"), to deal
-- in the Software without restriction, including without limitation the rights
-- to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
-- copies of the Software, and to permit persons to whom the Software is
-- furnished to do so, subject to the following conditions:
--
-- The above copyright notice and this permission notice shall be included in
-- all copies or substantial portions of the Software.
--
-- THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
-- IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
-- FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
-- AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
-- LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
-- OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
-- THE SOFTWARE.

-- Timed TX bursts through fifo_reader, checked sample by sample.
--
-- The sample FIFO holds NBURSTS * MSGS_PER_BURST full messages, as the FX3
-- GPIF writes them: 1022 64-bit words of samples per 2048-word DMA buffer, or
-- 1020 in 12-bit packed mode, whose GPIF also drops 4 pad words. The meta
-- FIFO holds one header per message. The messages of a burst have contiguous
-- timestamps; bursts are GAP samples apart (GAP = 0: one continuous stream).
--
-- Every sample the reader presents with data_v = '1' (the DAC latches only
-- those) must be the next sample of its channel, and must leave at the same
-- latency from its own timestamp as the first sample did. A sample of a later
-- burst that leaves before its time, a sample held back until the next burst,
-- a lost or repeated word: each one shows up as a latency or value mismatch.
--
-- Run with GHDL (from hdl/fpga):
--   ghdl -a --std=08 platforms/common/bladerf/vhdl/fx3_gpif_p.vhd \
--       ip/nuand/synthesis/fifo_readwrite_p.vhd \
--       ip/nuand/synthesis/fifo_reader.vhd \
--       ip/nuand/simulation/fifo_reader_burst_tb.vhd
--   ghdl -e --std=08 fifo_reader_burst_tb
--   ghdl -r --std=08 fifo_reader_burst_tb -gNCH=2 -gFMT=16 -gGAP=1000

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;
library std;
    use std.env.all;
library work;
    use work.fifo_readwrite_p.all;
    use work.fx3_gpif_p.all;

entity fifo_reader_burst_tb is
    generic (
        NCH            : natural := 1;     -- enabled channels: 1 or 2
        FMT            : natural := 16;    -- 16, 8 or 12 (12 = packed)
        TS_DIV         : natural := 2;     -- clocks per timestamp tick
        REQ_PHASE      : natural := 0;     -- data_req phase within a tick
        NBURSTS        : natural := 6;
        MSGS_PER_BURST : natural := 2;
        GAP            : natural := 1000;  -- samples between bursts
        FIRST_TS       : natural := 3000;
        HS             : boolean := false;  -- USB 2.0: 1024-word buffers
        -- The host falls behind: the sample FIFO runs empty for STARVE_LEN
        -- clocks in the middle of burst STARVE_BURST. That burst's later
        -- samples leave late; every later burst must be on time again.
        STARVE_BURST   : natural := 999;
        STARVE_LEN     : natural := 500
    );
end entity;

architecture sim of fifo_reader_burst_tb is

    constant NSTREAMS : natural := 2;      -- as on the bladeRF 2.0 micro

    -- Bits per lane (one I/Q pair of one channel) on the FIFO bus, and bits
    -- per I or Q value within it.
    function lane_w return natural is
    begin
        case FMT is
            when 8      => return 16;
            when 12     => return 24;
            when others => return 32;
        end case;
    end function;

    function val_bits return natural is
    begin
        if FMT = 8 then return 8; else return 12; end if;
    end function;

    function words_per_msg return natural is
        variable b : natural;
    begin
        if HS then b := GPIF_BUF_SIZE_HS; else b := GPIF_BUF_SIZE_SS; end if;
        if FMT = 12 then return (b - 8) / 2;
        else             return (b - 4) / 2;
        end if;
    end function;

    constant W        : natural := lane_w;
    constant B        : natural := val_bits;
    constant WPM      : natural := words_per_msg;
    constant LPM      : natural := WPM * 64 / W;       -- lanes per message
    constant SPM      : natural := LPM / NCH;          -- samples per channel
    constant NMSGS    : natural := NBURSTS * MSGS_PER_BURST;
    constant NWORDS   : natural := NMSGS * WPM;
    constant NSAMPLES : natural := NMSGS * SPM;        -- per channel

    -- Timestamp of message m
    function msg_ts(m : natural) return natural is
        variable bi, j : natural;
    begin
        bi := m / MSGS_PER_BURST;
        j  := m mod MSGS_PER_BURST;
        return FIRST_TS + bi * (MSGS_PER_BURST * SPM + GAP) + j * SPM;
    end function;

    -- When sample k of a channel is due
    function due(k : natural) return natural is
    begin
        return msg_ts(k / SPM) + (k mod SPM);
    end function;

    function val_i(k : natural) return natural is
    begin
        return k mod 2**B;
    end function;

    function val_q(c, k : natural) return natural is
    begin
        return (k / 2**B + 5 * c + 1) mod 2**B;
    end function;

    -- Lane l holds sample l / NCH of channel l mod NCH
    function lane(l : natural) return std_logic_vector is
        variable v : std_logic_vector(W-1 downto 0) := (others => '0');
        variable c, k : natural;
    begin
        c := l mod NCH;
        k := l / NCH;
        v(B-1 downto 0)         := std_logic_vector(to_unsigned(val_i(k), B));
        v(W/2+B-1 downto W/2)   := std_logic_vector(to_unsigned(val_q(c, k), B));
        return v;
    end function;

    -- 64-bit FIFO word w of the continuous lane stream, LSB first
    function word(wi : natural) return std_logic_vector is
        variable v  : std_logic_vector(63 downto 0) := (others => '0');
        variable lv : std_logic_vector(W-1 downto 0);
        variable gb : natural;
    begin
        for l in (64 * wi) / W to (64 * wi + 63) / W loop
            lv := lane(l);
            for j in 0 to W-1 loop
                gb := l * W + j;
                if gb >= 64 * wi and gb <= 64 * wi + 63 then
                    v(gb - 64 * wi) := lv(j);
                end if;
            end loop;
        end loop;
        return v;
    end function;

    function hdr(ts : natural) return std_logic_vector is
        variable v : std_logic_vector(127 downto 0) := (others => '0');
    begin
        v(95 downto 32) := std_logic_vector(to_unsigned(ts, 64));
        return v;
    end function;

    signal clock      : std_logic := '0';
    signal reset      : std_logic := '1';
    signal enable     : std_logic := '0';
    signal usb_speed  : std_logic := '0';
    signal eight_bit  : std_logic := '0';
    signal packed_en  : std_logic := '0';
    signal timestamp  : unsigned(63 downto 0) := (others => '0');
    signal phase      : natural range 0 to TS_DIV-1 := 0;

    signal widx       : natural := 0;
    signal starve     : natural := 0;
    signal starved    : boolean := false;
    signal fifo_read  : std_logic;
    signal fifo_empty : std_logic;
    signal fifo_data  : std_logic_vector(63 downto 0);

    signal midx       : natural := 0;
    signal m_read     : std_logic;
    signal m_empty    : std_logic;
    signal m_data     : std_logic_vector(127 downto 0);

    signal pkt_ctrl   : packet_control_t;
    signal pkt_empty  : std_logic;
    signal in_ctrl    : sample_controls_t(0 to NSTREAMS-1) := (others => SAMPLE_CONTROL_DISABLE);
    signal out_smp    : sample_streams_t(0 to NSTREAMS-1);
    signal uf_led     : std_logic;
    signal uf_count   : unsigned(63 downto 0);

    type nat_arr is array(0 to NSTREAMS-1) of natural;
    type int_arr is array(0 to NSTREAMS-1) of integer;
    signal got        : nat_arr := (others => 0);
    signal errors     : natural := 0;

begin

    clock <= not clock after 4 ns;

    usb_speed <= '1' when HS       else '0';
    eight_bit <= '1' when FMT = 8  else '0';
    packed_en <= '1' when FMT = 12 else '0';

    -- Sample clock: the timestamp ticks once every TS_DIV clocks, and the
    -- DAC asks for one sample per tick on every enabled channel.
    tick : process(clock)
    begin
        if rising_edge(clock) and reset = '0' then
            if phase = TS_DIV-1 then
                phase     <= 0;
                timestamp <= timestamp + 1;
            else
                phase <= phase + 1;
            end if;
        end if;
    end process;

    req : process(all)
    begin
        for c in 0 to NSTREAMS-1 loop
            in_ctrl(c).enable   <= '1' when c < NCH else '0';
            in_ctrl(c).data_req <= '1' when c < NCH and phase = REQ_PHASE and enable = '1' else '0';
        end loop;
    end process;

    -- Show-ahead sample and meta FIFOs, filled with the whole stream up front
    -- as a host that is ahead of time would keep them.
    fifo_data  <= word(widx) when widx < NWORDS else (others => '0');
    fifo_empty <= '1' when widx >= NWORDS or starve > 0 else '0';
    m_data     <= hdr(msg_ts(midx)) when midx < NMSGS else (others => '0');
    m_empty    <= '1' when midx >= NMSGS else '0';

    pop : process(clock)
    begin
        if rising_edge(clock) then
            -- A show-ahead FIFO runs empty only once its head word is read:
            -- start starving on the read that leaves word STARVE_AT at the
            -- head.
            if starve > 0 then
                starve <= starve - 1;
            elsif not starved and fifo_read = '1' and
                  widx + 1 = (STARVE_BURST * MSGS_PER_BURST * WPM) + (MSGS_PER_BURST * WPM) / 2 then
                starve  <= STARVE_LEN;
                starved <= true;
            end if;
            if fifo_read = '1' then
                assert widx < NWORDS report "read from an empty sample FIFO" severity failure;
                widx <= widx + 1;
            end if;
            if m_read = '1' then
                assert midx < NMSGS report "read from an empty meta FIFO" severity failure;
                midx <= midx + 1;
            end if;
        end if;
    end process;

    U_fifo_reader : entity work.fifo_reader
        generic map (
            NUM_STREAMS           => NSTREAMS,
            FIFO_READ_THROTTLE    => 0,
            FIFO_USEDW_WIDTH      => 12,
            FIFO_DATA_WIDTH       => 64,
            META_FIFO_USEDW_WIDTH => 3,
            META_FIFO_DATA_WIDTH  => 128
        )
        port map (
            clock                 => clock,
            reset                 => reset,
            enable                => enable,
            usb_speed             => usb_speed,
            meta_en               => '1',
            packet_en             => '0',
            eight_bit_mode_en     => eight_bit,
            highly_packed_mode_en => packed_en,
            timestamp             => timestamp,
            fifo_usedw            => (others => '1'),
            fifo_read             => fifo_read,
            fifo_empty            => fifo_empty,
            fifo_data             => fifo_data,
            fifo_holdoff          => '0',
            packet_control        => pkt_ctrl,
            packet_empty          => pkt_empty,
            packet_ready          => '0',
            meta_fifo_usedw       => "001",
            meta_fifo_read        => m_read,
            meta_fifo_empty       => m_empty,
            meta_fifo_data        => m_data,
            in_sample_controls    => in_ctrl,
            out_samples           => out_smp,
            underflow_led         => uf_led,
            underflow_count       => uf_count,
            underflow_duration    => x"ffff"
        );

    check : process(clock)
        variable lat     : int_arr;
        variable have    : boolean_vector(0 to NSTREAMS-1) := (others => false);
        variable k, gi, gq, d : integer;
        variable n       : natural;
    begin
        if rising_edge(clock) and reset = '0' then
            n := errors;
            for c in 0 to NCH-1 loop
                if out_smp(c).data_v = '1' then
                    k := got(c);
                    if FMT = 8 then
                        gi := to_integer(unsigned(out_smp(c).data_i(11 downto 4)));
                        gq := to_integer(unsigned(out_smp(c).data_q(11 downto 4)));
                    else
                        gi := to_integer(unsigned(out_smp(c).data_i(11 downto 0)));
                        gq := to_integer(unsigned(out_smp(c).data_q(11 downto 0)));
                    end if;
                    if k >= NSAMPLES then
                        if n < 20 then
                            report "ch" & integer'image(c) & ": extra sample after the last one" severity error;
                        end if;
                        n := n + 1;
                    else
                        d := to_integer(timestamp) - due(k);
                        if not have(c) then
                            lat(c)  := d;
                            have(c) := true;
                            report "ch" & integer'image(c) & ": latency " & integer'image(d);
                        end if;
                        if gi /= val_i(k) or gq /= val_q(c, k) or
                           (d /= lat(c) and k / SPM / MSGS_PER_BURST /= STARVE_BURST) then
                            if n < 20 then
                                report "ch" & integer'image(c) &
                                       " sample " & integer'image(k) &
                                       " (burst " & integer'image(k / SPM / MSGS_PER_BURST) &
                                       ", msg " & integer'image(k / SPM) &
                                       ", pos " & integer'image(k mod SPM) & ")" &
                                       ": latency " & integer'image(d) &
                                       " (expected " & integer'image(lat(c)) & ")" &
                                       ", I/Q " & integer'image(gi) & "/" & integer'image(gq) &
                                       " (expected " & integer'image(val_i(k)) & "/" &
                                       integer'image(val_q(c, k)) & ")"
                                    severity error;
                            end if;
                            n := n + 1;
                        end if;
                    end if;
                    got(c) <= k + 1;
                end if;
            end loop;
            errors <= n;
        end if;
    end process;

    stim : process
        variable last : natural;
    begin
        wait for 40 ns;
        reset  <= '0';
        wait for 16 ns;
        enable <= '1';

        last := msg_ts(NMSGS-1) + SPM;
        wait until timestamp > to_unsigned(last + 200, 64);
        wait until rising_edge(clock);

        report "NCH=" & integer'image(NCH) & " FMT=" & integer'image(FMT) &
               " TS_DIV=" & integer'image(TS_DIV) & " GAP=" & integer'image(GAP) &
               " HS=" & boolean'image(HS) & " STARVE_BURST=" & integer'image(STARVE_BURST) &
               " samples/msg=" & integer'image(SPM) &
               ": delivered " & integer'image(got(0)) & "/" & integer'image(NSAMPLES) &
               ", errors " & integer'image(errors);

        for c in 0 to NCH-1 loop
            if got(c) /= NSAMPLES then
                report "ch" & integer'image(c) & " delivered " & integer'image(got(c)) &
                       " of " & integer'image(NSAMPLES) & " samples" severity error;
            end if;
        end loop;

        if errors = 0 and got(0) = NSAMPLES and (NCH = 1 or got(1) = NSAMPLES) then
            report "PASS";
        else
            report "FAIL";
        end if;
        finish;
    end process;

end architecture;
