-------------------------------------------------------------------------
-- H264 dequantise for residuals - VHDL
-- 
-- Written by Andy Henson
-- Copyright (c) 2008 Zexia Access Ltd
-- All rights reserved.
--
-- Redistribution and use in source and binary forms, with or without
-- modification, are permitted provided that the following conditions are met:
--    * Redistributions of source code must retain the above copyright
--      notice, this list of conditions and the following disclaimer.
--    * Redistributions in binary form must reproduce the above copyright
--      notice, this list of conditions and the following disclaimer in the
--      documentation and/or other materials provided with the distribution.
--    * Neither the name of the Zexia Access Ltd nor the
--      names of its contributors may be used to endorse or promote products
--      derived from this software without specific prior written permission.
--
-- THIS SOFTWARE IS PROVIDED BY ZEXIA ACCESS LTD ``AS IS'' AND ANY
-- EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
-- WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
-- DISCLAIMED. IN NO EVENT SHALL ZEXIA ACCESS LTD OR ANDY HENSON BE LIABLE FOR ANY
-- DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
-- (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
-- LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
-- ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
-- (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
-- SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
-------------------------------------------------------------------------

-- This is the core inverse-quantisation for H264 for 4x4 residuals

-- Input: Z (clipped scaled quantised coefficients) in reverse zigzag order at TU
-- Output: W (de-quantised prescaled for inverse transform) at TU+3

-- ENABLE should be high for duration of 4x4 subblock
-- when ENABLE goes low, counters will be reset to prepare for new transform
-- there is no requirement for ENABLE to go low; subblocks can be back-to-back
-- only one quantise per clock in this version
-- DCCI is input saying it's a 2x2 DC block and quantising it appropriately
-- this also copes with resetting counters for next 4x4 block

-- 3 clock latency on dequantise: latch, multiply, scale
-- there's no clipping by definition

-- XST: was 67 slices + 1 MULT18X18; 204 MHz; Xpower 2mW @ 120MHz

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.STD_LOGIC_ARITH.ALL;
use IEEE.STD_LOGIC_SIGNED.ALL;	--note: signed
use ieee.numeric_std.ALL;

entity h264dequantise is
	generic (
		LASTADVANCE : integer := 1
	);
	port (
		CLK : in std_logic;					--pixel clock
		ENABLE : in std_logic;				--values transfered only when this is 1
		QP : in std_logic_vector(5 downto 0);	--0..51 as specified in standard
		ZIN : in std_logic_vector(15 downto 0);
		DCCI : in std_logic;					--2x2 DC chroma in
		CHROMA : in std_logic := '0';			--chroma sample (AC): use QPc; DCCI implies chroma
		LAST : out std_logic := '0';			--set when last coeff about to be input
		WOUT : out std_logic_vector(15 downto 0) := (others=>'0');
		DCCO : out std_logic := '0';			--2x2 DC chroma out
		VALID : out std_logic := '0'			-- enable delayed to same as YOUT timing
	);
end h264dequantise;

architecture hw of h264dequantise is
	--
	--chroma QP (QPc) from QPy, Table 8-15 with chroma_qp_index_offset = 0
	--(bit-string literals: see GH-1 in the project's docs/vendor-bugs.md)
	function chroma_qp(q : std_logic_vector(5 downto 0)) return std_logic_vector is
	begin
		case q is
			when "011110" => return "011101";	--30 -> 29
			when "011111" => return "011110";	--31 -> 30
			when "100000" => return "011111";	--32 -> 31
			when "100001" => return "100000";	--33 -> 32
			when "100010" => return "100000";	--34 -> 32
			when "100011" => return "100001";	--35 -> 33
			when "100100" => return "100010";	--36 -> 34
			when "100101" => return "100010";	--37 -> 34
			when "100110" => return "100011";	--38 -> 35
			when "100111" => return "100011";	--39 -> 35
			when "101000" => return "100100";	--40 -> 36
			when "101001" => return "100100";	--41 -> 36
			when "101010" => return "100101";	--42 -> 37
			when "101011" => return "100101";	--43 -> 37
			when "101100" => return "100101";	--44 -> 37
			when "101101" => return "100110";	--45 -> 38
			when "101110" => return "100110";	--46 -> 38
			when "101111" => return "100110";	--47 -> 38
			when "110000" => return "100111";	--48 -> 39
			when "110001" => return "100111";	--49 -> 39
			when "110010" => return "100111";	--50 -> 39
			when "110011" => return "100111";	--51 -> 39
			when others => return q;	--identity below 30
		end case;
	end function;
	signal zig : std_logic_vector(3 downto 0) := x"F";
	signal qp0 : std_logic_vector(5 downto 0);			--QP for this input sample
	signal qp1 : std_logic_vector(5 downto 0) := (others=>'0');	--qp0 at the latch stage
	signal qp2 : std_logic_vector(5 downto 0) := (others=>'0');	--qp0 at the scale stage
	signal qmf : std_logic_vector(5 downto 0) := (others=>'0');
	signal qmfA : std_logic_vector(4 downto 0) := (others=>'0');
	signal qmfB : std_logic_vector(4 downto 0) := (others=>'0');
	signal qmfC : std_logic_vector(4 downto 0) := (others=>'0');
	signal enab1 : std_logic := '0';
	signal enab2 : std_logic := '0';
	signal dcc1 : std_logic := '0';
	signal dcc2 : std_logic := '0';
	signal z1 : std_logic_vector(15 downto 0) := (others=>'0');
	signal w2 : std_logic_vector(22 downto 0) := (others=>'0');
	--
begin
	qp0 <= chroma_qp(QP) when CHROMA='1' or DCCI='1' else QP;
	--quantisation multiplier factors as per std
	--we need to multiply by qmf and shift by QP/6
	qmfA <=
		CONV_STD_LOGIC_VECTOR(10,5) when ('0'&qp0)=0 or ('0'&qp0)=6 or ('0'&qp0)=12 or ('0'&qp0)=18 or ('0'&qp0)=24 or ('0'&qp0)=30 or ('0'&qp0)=36 or ('0'&qp0)=42 or ('0'&qp0)=48 else
		CONV_STD_LOGIC_VECTOR(11,5) when ('0'&qp0)=1 or ('0'&qp0)=7 or ('0'&qp0)=13 or ('0'&qp0)=19 or ('0'&qp0)=25 or ('0'&qp0)=31 or ('0'&qp0)=37 or ('0'&qp0)=43 or ('0'&qp0)=49 else
		CONV_STD_LOGIC_VECTOR(13,5) when ('0'&qp0)=2 or ('0'&qp0)=8 or ('0'&qp0)=14 or ('0'&qp0)=20 or ('0'&qp0)=26 or ('0'&qp0)=32 or ('0'&qp0)=38 or ('0'&qp0)=44 or ('0'&qp0)=50 else
		CONV_STD_LOGIC_VECTOR(14,5) when ('0'&qp0)=3 or ('0'&qp0)=9 or ('0'&qp0)=15 or ('0'&qp0)=21 or ('0'&qp0)=27 or ('0'&qp0)=33 or ('0'&qp0)=39 or ('0'&qp0)=45 or ('0'&qp0)=51 else
		CONV_STD_LOGIC_VECTOR(16,5) when ('0'&qp0)=4 or ('0'&qp0)=10 or ('0'&qp0)=16 or ('0'&qp0)=22 or ('0'&qp0)=28 or ('0'&qp0)=34 or ('0'&qp0)=40 or ('0'&qp0)=46 else
		CONV_STD_LOGIC_VECTOR(18,5);
	qmfB <=
		CONV_STD_LOGIC_VECTOR(16,5) when ('0'&qp0)=0 or ('0'&qp0)=6 or ('0'&qp0)=12 or ('0'&qp0)=18 or ('0'&qp0)=24 or ('0'&qp0)=30 or ('0'&qp0)=36 or ('0'&qp0)=42 or ('0'&qp0)=48 else
		CONV_STD_LOGIC_VECTOR(18,5) when ('0'&qp0)=1 or ('0'&qp0)=7 or ('0'&qp0)=13 or ('0'&qp0)=19 or ('0'&qp0)=25 or ('0'&qp0)=31 or ('0'&qp0)=37 or ('0'&qp0)=43 or ('0'&qp0)=49 else
		CONV_STD_LOGIC_VECTOR(20,5) when ('0'&qp0)=2 or ('0'&qp0)=8 or ('0'&qp0)=14 or ('0'&qp0)=20 or ('0'&qp0)=26 or ('0'&qp0)=32 or ('0'&qp0)=38 or ('0'&qp0)=44 or ('0'&qp0)=50 else
		CONV_STD_LOGIC_VECTOR(23,5) when ('0'&qp0)=3 or ('0'&qp0)=9 or ('0'&qp0)=15 or ('0'&qp0)=21 or ('0'&qp0)=27 or ('0'&qp0)=33 or ('0'&qp0)=39 or ('0'&qp0)=45 or ('0'&qp0)=51 else
		CONV_STD_LOGIC_VECTOR(25,5) when ('0'&qp0)=4 or ('0'&qp0)=10 or ('0'&qp0)=16 or ('0'&qp0)=22 or ('0'&qp0)=28 or ('0'&qp0)=34 or ('0'&qp0)=40 or ('0'&qp0)=46 else
		CONV_STD_LOGIC_VECTOR(29,5);
	qmfC <=
		CONV_STD_LOGIC_VECTOR(13,5) when ('0'&qp0)=0 or ('0'&qp0)=6 or ('0'&qp0)=12 or ('0'&qp0)=18 or ('0'&qp0)=24 or ('0'&qp0)=30 or ('0'&qp0)=36 or ('0'&qp0)=42 or ('0'&qp0)=48 else
		CONV_STD_LOGIC_VECTOR(14,5) when ('0'&qp0)=1 or ('0'&qp0)=7 or ('0'&qp0)=13 or ('0'&qp0)=19 or ('0'&qp0)=25 or ('0'&qp0)=31 or ('0'&qp0)=37 or ('0'&qp0)=43 or ('0'&qp0)=49 else
		CONV_STD_LOGIC_VECTOR(16,5) when ('0'&qp0)=2 or ('0'&qp0)=8 or ('0'&qp0)=14 or ('0'&qp0)=20 or ('0'&qp0)=26 or ('0'&qp0)=32 or ('0'&qp0)=38 or ('0'&qp0)=44 or ('0'&qp0)=50 else
		CONV_STD_LOGIC_VECTOR(18,5) when ('0'&qp0)=3 or ('0'&qp0)=9 or ('0'&qp0)=15 or ('0'&qp0)=21 or ('0'&qp0)=27 or ('0'&qp0)=33 or ('0'&qp0)=39 or ('0'&qp0)=45 or ('0'&qp0)=51 else
		CONV_STD_LOGIC_VECTOR(20,5) when ('0'&qp0)=4 or ('0'&qp0)=10 or ('0'&qp0)=16 or ('0'&qp0)=22 or ('0'&qp0)=28 or ('0'&qp0)=34 or ('0'&qp0)=40 or ('0'&qp0)=46 else
		CONV_STD_LOGIC_VECTOR(23,5);
	--
process(CLK)
begin
	if rising_edge(CLK) then
		if ENABLE='0' or DCCI='1' then
			zig <= x"F";
		else
			zig <= zig - 1;
		end if;
		--
		if zig=LASTADVANCE then
			LAST <= '1';
		else
			LAST <= '0';
		end if;
		--
		enab1 <= ENABLE;
		enab2 <= enab1;
		VALID <= enab2;
		dcc1 <= DCCI;
		dcc2 <= dcc1;
		DCCO <= dcc2;
		--
		if ENABLE='1' then
			qp1 <= qp0;
			if DCCI='1' then
				--positions 0,0 use table A; x1
				qmf <= '0'&qmfA;
			elsif zig=x"0" or zig=x"3" or zig=x"5" or zig=x"B" or DCCI='1' then
				--positions 0,0; 0,2; 2,0; 2,2 use table A; x2
				qmf <= qmfA&'0';
			elsif zig=x"4" or zig=x"A" or zig=x"C" or zig=x"F" then
				--positions 1,1; 1,3; 3,1; 3,3 need table B; x2
				qmf <= qmfB&'0';
			else
				--other positions: table C; x2
				qmf <= qmfC&'0';
			end if;
			z1 <= ZIN;	--data ready for scaling
		end if;
		if enab1='1' then
			qp2 <= qp1;
			w2 <= z1 * ('0'&qmf);		-- quantise
		end if;
		if enab2='1' then
			--here apply ">>1" to undo the x2 above, unless DCC where ">>1" needed
			--we don't clip because the stream is guarranteed to fit in 16bits
			--bit(0) is forced to zero in non-DC cases to meet standard
			if ('0'&qp2) < 6 then
				WOUT <= w2(16 downto 1);
			elsif ('0'&qp2) < 12 then
				WOUT <= w2(15 downto 1)&(w2(0) and dcc2);
			elsif ('0'&qp2) < 18 then
				WOUT <= w2(14 downto 1)&(w2(0) and dcc2)&b"0";
			elsif ('0'&qp2) < 24 then
				WOUT <= w2(13 downto 1)&(w2(0) and dcc2)&b"00";
			elsif ('0'&qp2) < 30 then
				WOUT <= w2(12 downto 1)&(w2(0) and dcc2)&b"000";
			elsif ('0'&qp2) < 36 then
				WOUT <= w2(11 downto 1)&(w2(0) and dcc2)&b"0000";
			elsif ('0'&qp2) < 42 then
				WOUT <= w2(10 downto 1)&(w2(0) and dcc2)&b"00000";
			elsif ('0'&qp2) < 48 then
				WOUT <= w2(9 downto 1)&(w2(0) and dcc2)&b"000000";
			else	--48..51
				WOUT <= w2(8 downto 1)&(w2(0) and dcc2)&b"0000000";
			end if;
		end if;
	end if;
end process;
	--
end hw;
