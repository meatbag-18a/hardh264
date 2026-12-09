-------------------------------------------------------------------------
-- H264 quantise for residuals - VHDL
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

-- This is the core quantisation for H264 for 4x4 residuals

-- Input: YN00..YN33 the input matrix in zigzag order (at time TQ)
-- Output: Z (clipped scaled quantised coefficients) in reverse zigzag order at TQ+4

-- ENABLE should be high for duration of 4x4 subblock
-- when ENABLE goes low, counters will be reset to prepare for new transform
-- there is no requirement for ENABLE to go low; subblocks can be back-to-back
-- only one quantise per clock in this version

-- 4 clock latency on quantise: latch, multiply, scale, clip.

-- XST: 93 slices + 1 MULT18X18; 211 MHz; Xpower 2mW @ 120MHz
-- CycloneIII: 156 LEs + 2 MUL(9bit); 163 MHz

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.STD_LOGIC_ARITH.ALL;
use IEEE.STD_LOGIC_SIGNED.ALL;	--note: signed
use ieee.numeric_std.ALL;

entity h264quantise is
	port (
		CLK : in std_logic;					--pixel clock
		ENABLE : in std_logic;				--values transfered only when this is 1
		QP : in std_logic_vector(5 downto 0);	--0..51 as specified in standard
		DCCI : in std_logic;					--2x2 DC chroma in
		CHROMA : in std_logic := '0';			--chroma sample (AC): use QPc; DCCI implies chroma
		YNIN : in std_logic_vector(15 downto 0);
		ZOUT : out std_logic_vector(11 downto 0) := (others=>'0');
		DCCO : out std_logic;					--2x2 DC chroma out
		CHROMAO : out std_logic := '0';		--CHROMA or DCCI, delayed to ZOUT timing
		VALID : out std_logic := '0'			-- enable delayed to same as YOUT timing
	);
end h264quantise;

architecture hw of h264quantise is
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
	signal chr1, chr2, chr3 : std_logic := '0';
	signal qmf : std_logic_vector(13 downto 0) := (others=>'0');
	signal qmfA : std_logic_vector(13 downto 0) := (others=>'0');
	signal qmfB : std_logic_vector(13 downto 0) := (others=>'0');
	signal qmfC : std_logic_vector(13 downto 0) := (others=>'0');
	signal enab1 : std_logic := '0';
	signal enab2 : std_logic := '0';
	signal enab3 : std_logic := '0';
	signal dcc1 : std_logic := '0';
	signal dcc2 : std_logic := '0';
	signal dcc3 : std_logic := '0';
	signal yn1 : std_logic_vector(15 downto 0);
	signal zr : std_logic_vector(30 downto 0);
	signal zz : std_logic_vector(15 downto 0);
	--
begin
	qp0 <= chroma_qp(QP) when CHROMA='1' or DCCI='1' else QP;
	--quantisation multiplier factors
	--we need to multiply by PF (to complete transform) and divide by quantisation qstep (ie QP rescaled)
	--so we transform it PF/qstep(QP) to qmf/2^n and do a single multiply
	qmfA <=
		CONV_STD_LOGIC_VECTOR(13107,14) when ('0'&qp0)=0 or ('0'&qp0)=6 or ('0'&qp0)=12 or ('0'&qp0)=18 or ('0'&qp0)=24 or ('0'&qp0)=30 or ('0'&qp0)=36 or ('0'&qp0)=42 or ('0'&qp0)=48 else
		CONV_STD_LOGIC_VECTOR(11916,14) when ('0'&qp0)=1 or ('0'&qp0)=7 or ('0'&qp0)=13 or ('0'&qp0)=19 or ('0'&qp0)=25 or ('0'&qp0)=31 or ('0'&qp0)=37 or ('0'&qp0)=43 or ('0'&qp0)=49 else
		CONV_STD_LOGIC_VECTOR(10082,14) when ('0'&qp0)=2 or ('0'&qp0)=8 or ('0'&qp0)=14 or ('0'&qp0)=20 or ('0'&qp0)=26 or ('0'&qp0)=32 or ('0'&qp0)=38 or ('0'&qp0)=44 or ('0'&qp0)=50 else
		CONV_STD_LOGIC_VECTOR(9362,14) when ('0'&qp0)=3 or ('0'&qp0)=9 or ('0'&qp0)=15 or ('0'&qp0)=21 or ('0'&qp0)=27 or ('0'&qp0)=33 or ('0'&qp0)=39 or ('0'&qp0)=45 or ('0'&qp0)=51 else
		CONV_STD_LOGIC_VECTOR(8192,14) when ('0'&qp0)=4 or ('0'&qp0)=10 or ('0'&qp0)=16 or ('0'&qp0)=22 or ('0'&qp0)=28 or ('0'&qp0)=34 or ('0'&qp0)=40 or ('0'&qp0)=46 else
		CONV_STD_LOGIC_VECTOR(7282,14);
	qmfB <=
		CONV_STD_LOGIC_VECTOR(5243,14) when ('0'&qp0)=0 or ('0'&qp0)=6 or ('0'&qp0)=12 or ('0'&qp0)=18 or ('0'&qp0)=24 or ('0'&qp0)=30 or ('0'&qp0)=36 or ('0'&qp0)=42 or ('0'&qp0)=48 else
		CONV_STD_LOGIC_VECTOR(4660,14) when ('0'&qp0)=1 or ('0'&qp0)=7 or ('0'&qp0)=13 or ('0'&qp0)=19 or ('0'&qp0)=25 or ('0'&qp0)=31 or ('0'&qp0)=37 or ('0'&qp0)=43 or ('0'&qp0)=49 else
		CONV_STD_LOGIC_VECTOR(4194,14) when ('0'&qp0)=2 or ('0'&qp0)=8 or ('0'&qp0)=14 or ('0'&qp0)=20 or ('0'&qp0)=26 or ('0'&qp0)=32 or ('0'&qp0)=38 or ('0'&qp0)=44 or ('0'&qp0)=50 else
		CONV_STD_LOGIC_VECTOR(3647,14) when ('0'&qp0)=3 or ('0'&qp0)=9 or ('0'&qp0)=15 or ('0'&qp0)=21 or ('0'&qp0)=27 or ('0'&qp0)=33 or ('0'&qp0)=39 or ('0'&qp0)=45 or ('0'&qp0)=51 else
		CONV_STD_LOGIC_VECTOR(3355,14) when ('0'&qp0)=4 or ('0'&qp0)=10 or ('0'&qp0)=16 or ('0'&qp0)=22 or ('0'&qp0)=28 or ('0'&qp0)=34 or ('0'&qp0)=40 or ('0'&qp0)=46 else
		CONV_STD_LOGIC_VECTOR(2893,14);
	qmfC <=
		CONV_STD_LOGIC_VECTOR(8066,14) when ('0'&qp0)=0 or ('0'&qp0)=6 or ('0'&qp0)=12 or ('0'&qp0)=18 or ('0'&qp0)=24 or ('0'&qp0)=30 or ('0'&qp0)=36 or ('0'&qp0)=42 or ('0'&qp0)=48 else
		CONV_STD_LOGIC_VECTOR(7490,14) when ('0'&qp0)=1 or ('0'&qp0)=7 or ('0'&qp0)=13 or ('0'&qp0)=19 or ('0'&qp0)=25 or ('0'&qp0)=31 or ('0'&qp0)=37 or ('0'&qp0)=43 or ('0'&qp0)=49 else
		CONV_STD_LOGIC_VECTOR(6554,14) when ('0'&qp0)=2 or ('0'&qp0)=8 or ('0'&qp0)=14 or ('0'&qp0)=20 or ('0'&qp0)=26 or ('0'&qp0)=32 or ('0'&qp0)=38 or ('0'&qp0)=44 or ('0'&qp0)=50 else
		CONV_STD_LOGIC_VECTOR(5825,14) when ('0'&qp0)=3 or ('0'&qp0)=9 or ('0'&qp0)=15 or ('0'&qp0)=21 or ('0'&qp0)=27 or ('0'&qp0)=33 or ('0'&qp0)=39 or ('0'&qp0)=45 or ('0'&qp0)=51 else
		CONV_STD_LOGIC_VECTOR(5243,14) when ('0'&qp0)=4 or ('0'&qp0)=10 or ('0'&qp0)=16 or ('0'&qp0)=22 or ('0'&qp0)=28 or ('0'&qp0)=34 or ('0'&qp0)=40 or ('0'&qp0)=46 else
		CONV_STD_LOGIC_VECTOR(4559,14);
	--
process(CLK)
	variable rr : std_logic_vector(2 downto 0);
begin
	if rising_edge(CLK) then
		if ENABLE='0' or DCCI='1' then
			zig <= x"F";
		else
			zig <= zig - 1;
		end if;
		--
		enab1 <= ENABLE;
		enab2 <= enab1;
		enab3 <= enab2;
		VALID <= enab3;
		--
		dcc1 <= DCCI;
		dcc2 <= dcc1;
		dcc3 <= dcc2;
		DCCO <= dcc3;
		chr1 <= CHROMA or DCCI;
		chr2 <= chr1;
		chr3 <= chr2;
		CHROMAO <= chr3;
		--
		if ENABLE='1' then
			qp1 <= qp0;
			if DCCI='1' then
				--dc uses 0,0 parameters div 2
				qmf <= '0'&qmfA(13 downto 1);
			elsif zig=x"0" or zig=x"3" or zig=x"5" or zig=x"B" then
				--positions 0,0; 0,2; 2,0; 2,2 need one set of parameters
				qmf <= qmfA;
			elsif zig=x"4" or zig=x"A" or zig=x"C" or zig=x"F" then
				--positions 1,1; 1,3; 3,1; 3,3 need another set of parameters
				qmf <= qmfB;
			else
				--other positions: default parameters
				qmf <= qmfC;
			end if;
			yn1 <= YNIN;	--data ready for scaling
		end if;
		if enab1='1' then
			qp2 <= qp1;
			zr <= yn1 * ('0'&qmf);		--quantise
		end if;
		--two bits of rounding (and leading zero)
		--rr := b"010";			--simple round-to-middle
		--rr := b"000";			--no rounding (=> -ve numbers round away from zero)
		rr := b"0"&zr(29)&'1';	--round to zero if <0.75
		if enab2='1' then
			if ('0'&qp2) < 6 then
				zz <= zr(28 downto 13) + rr;
			elsif ('0'&qp2) < 12 then
				zz <= zr(29 downto 14) + rr;
			elsif ('0'&qp2) < 18 then
				zz <= zr(30 downto 15) + rr;
			elsif ('0'&qp2) < 24 then
				zz <= sxt(zr(30 downto 16),16) + rr;
			elsif ('0'&qp2) < 30 then
				zz <= sxt(zr(30 downto 17),16) + rr;
			elsif ('0'&qp2) < 36 then
				zz <= sxt(zr(30 downto 18),16) + rr;
			elsif ('0'&qp2) < 42 then
				zz <= sxt(zr(30 downto 19),16) + rr;
			elsif ('0'&qp2) < 48 then
				zz <= sxt(zr(30 downto 20),16) + rr;
			else	--48..51
				zz <= sxt(zr(30 downto 21),16) + rr;
			end if;
		end if;
		if enab3='1' then
			if zz(15)=zz(14) and zz(15)=zz(13) and zz(13 downto 2)/=x"800" then
				ZOUT <= zz(13 downto 2);
			elsif zz(15)='0' then
				ZOUT <= x"7FF";		--clip max
			else
				ZOUT <= x"801";		--clip min
			end if;
		end if;
	end if;
end process;
	--
end hw;
