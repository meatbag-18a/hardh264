-------------------------------------------------------------------------
-- H264 dc transform - VHDL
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

-- This is the dc transform for H264, without quantisation
-- this acts on a 2x2 matrix
-- this is both the forward and inverse transform

-- both input and output can be in stages, hence RESET input.

-- XST: 50 slices; 214 MHz

library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.STD_LOGIC_ARITH.ALL;
use IEEE.STD_LOGIC_UNSIGNED.ALL;
use ieee.numeric_std.ALL;

entity h264dctransform is
	generic (	
		TOGETHER : integer := 0				--1 if output kept together as one block
	);
	port (
		CLK2 : in std_logic;				--fast clock
		RESET : in std_logic;				--reset when 1
		READYI : out std_logic := '0';		--set when ready for ENABLE
		ENABLE : in std_logic;				--values input only when this is 1
		XXIN : in std_logic_vector(15 downto 0);	--input data values (reverse order)
		VALID : out std_logic := '0';				--values output only when this is 1
		YYOUT : out std_logic_vector(15 downto 0);	--output values (reverse order)
		READYO : in std_logic := '0'		--set when ready for ENABLE
	);
end h264dctransform;

architecture hw of h264dctransform is
	--
	-- Input and output have separate counters (ixx, oxx) and registers.
	-- Upstream shared one counter and one set of registers between them:
	-- a 2x2 arriving while the previous one was still held or being
	-- output overwrote it, and moved the shared counter off 0, which (with
	-- TOGETHER=1) started an output burst without READYO.
	-- A completed input 2x2 goes straight to the output registers when they
	-- are free (same timing as upstream), otherwise it is held in the input
	-- registers (ifull, READYI=0) until the output side has finished.
	--
	signal xxii : std_logic_vector(15 downto 0) := (others => '0');
	signal enablei : std_logic := '0';
	--input side: partial sums, and a completed 2x2 held while ifull
	signal xx00 : std_logic_vector(15 downto 0) := (others => '0');
	signal xx01 : std_logic_vector(15 downto 0) := (others => '0');
	signal xx10 : std_logic_vector(15 downto 0) := (others => '0');
	signal xx11 : std_logic_vector(15 downto 0) := (others => '0');
	signal ixx : std_logic_vector(1 downto 0) := b"00";
	signal ifull : std_logic := '0';
	--output side
	signal oo00 : std_logic_vector(15 downto 0) := (others => '0');
	signal oo01 : std_logic_vector(15 downto 0) := (others => '0');
	signal oo10 : std_logic_vector(15 downto 0) := (others => '0');
	signal oo11 : std_logic_vector(15 downto 0) := (others => '0');
	signal oxx : std_logic_vector(1 downto 0) := b"00";
	signal iout : std_logic := '0';
	--
begin
	--ready for the first value of a new 2x2: no 2x2 held, and none part-way
	--in (or still in the enablei register) while the output side is busy, so
	--whatever is in flight finds room when it completes
	READYI <= '1' when ifull='0' and not (iout='1' and (ixx/=0 or enablei='1')) else '0';
	--
process(CLK2)
	variable done_in : boolean;		--input 2x2 completes this cycle
	variable out_last : boolean;	--output emits its 4th value this cycle
	variable out_free : boolean;	--output registers free after this cycle
	variable n10 : std_logic_vector(15 downto 0);
	variable n11 : std_logic_vector(15 downto 0);
begin
	if rising_edge(CLK2) then
		enablei <= ENABLE;
		xxii <= XXIN;
		if RESET='1' then
			ixx <= b"00";
			oxx <= b"00";
			ifull <= '0';
			iout <= '0';
			VALID <= '0';
		else
			--output side
			out_last := false;
			if iout='1' and (READYO='1' or (TOGETHER=1 and oxx/=0)) then
				if oxx=0 then
					YYOUT <= oo00 + oo10;	--out in raster scan order
				elsif oxx=1 then
					YYOUT <= oo01 + oo11;
				elsif oxx=2 then
					YYOUT <= oo00 - oo10;
				else
					YYOUT <= oo01 - oo11;
					out_last := true;
				end if;
				oxx <= oxx+1;
				VALID <= '1';
			else
				VALID <= '0';
			end if;
			out_free := iout='0' or out_last;
			--
			--input side (raster scan order)
			done_in := false;
			n10 := xx10;
			n11 := xx11;
			if enablei='1' then
				assert ifull='0' or out_free
					report "h264dctransform: input overrun (ENABLE while READYI=0)" severity failure;
				if ixx=0 then
					xx00 <= xxii;
				elsif ixx=1 then
					xx00 <= xx00 + xxii;	--compute 2nd stage
					xx01 <= xx00 - xxii;
				elsif ixx=2 then
					xx10 <= xxii;
				else
					n10 := xx10 + xxii;		--compute 2nd stage
					n11 := xx10 - xxii;
					done_in := true;
				end if;
				ixx <= ixx+1;
			end if;
			--
			--hand a completed 2x2 to the output side
			if ifull='1' and out_free then
				oo00 <= xx00;
				oo01 <= xx01;
				oo10 <= xx10;
				oo11 <= xx11;
				iout <= '1';
				ifull <= '0';
			elsif done_in and out_free then
				oo00 <= xx00;
				oo01 <= xx01;
				oo10 <= n10;
				oo11 <= n11;
				iout <= '1';
			elsif done_in then
				xx10 <= n10;			--hold until the output side is free
				xx11 <= n11;
				ifull <= '1';
			elsif out_last then
				iout <= '0';
			end if;
		end if;
	end if;
end process;
	--
end hw; --of h264dctransform
