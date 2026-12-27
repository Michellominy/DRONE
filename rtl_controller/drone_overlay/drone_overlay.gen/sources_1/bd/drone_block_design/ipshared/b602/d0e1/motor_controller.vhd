library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity motor_controller is
    generic (
        CLK_FREQ             : integer := 100_000_000;
        PWM_FREQ             : integer := 400; -- Hz

        MIN_ALLOWED_MOTOR_US : integer := 1100; -- 10%
        MAX_ALLOWED_MOTOR_US : integer := 1250; -- 25%
        
        MIN_MOTOR_US : integer := 1000;
        MAX_MOTOR_US : integer := 2000
        );
    port (
        clk           : in  std_logic;
        rst           : in  std_logic;

        -- AXI Stream from mixer_module:
        -- Four Q16.16 values, one per motor.
        s_axis_tdata  : in  std_logic_vector(127 downto 0);
        s_axis_tvalid : in  std_logic;
        s_axis_tready : out std_logic;

        -- Control signals
        start_init    : in  std_logic;
        ready         : out std_logic;
        e_stop        : in  std_logic;

        -- Direct FPGA PWM output pins
        motor_pins    : out std_logic_vector(3 downto 0)
    );
end entity motor_controller;


architecture rtl of motor_controller is

    --------------------------------------------------------------------
    -- PWM timing
    --------------------------------------------------------------------

    constant PERIOD_TICKS : integer := CLK_FREQ / PWM_FREQ;
    constant TICKS_PER_US : integer := CLK_FREQ / 1_000_000;

    constant MIN_TICKS : integer :=
        MIN_MOTOR_US * TICKS_PER_US;

    constant MAX_TICKS : integer :=
        MAX_MOTOR_US * TICKS_PER_US;

    -- 3s arming interval.
    constant ARM_DELAY_TICKS : integer := CLK_FREQ * 3;


    --------------------------------------------------------------------
    -- Controller states
    --------------------------------------------------------------------

    type state_type is (
        S_UNINIT,
        S_ARM_DELAY,
        S_IDLE,
        S_ESTOP
    );

    signal state : state_type := S_UNINIT;


    --------------------------------------------------------------------
    -- State machine timer
    --------------------------------------------------------------------

    signal timer : integer range 0 to CLK_FREQ * 3 := 0;


    --------------------------------------------------------------------
    -- Motor pulse widths, measured in FPGA clock cycles
    --------------------------------------------------------------------

    signal m1_ticks : integer range 0 to PERIOD_TICKS := MIN_TICKS;
    signal m2_ticks : integer range 0 to PERIOD_TICKS := MIN_TICKS;
    signal m3_ticks : integer range 0 to PERIOD_TICKS := MIN_TICKS;
    signal m4_ticks : integer range 0 to PERIOD_TICKS := MIN_TICKS;


    --------------------------------------------------------------------
    -- Free-running PWM counter
    --------------------------------------------------------------------

    signal pwm_counter : integer range 0 to PERIOD_TICKS - 1 := 0;


    signal pwm_enabled : boolean := false;


    --------------------------------------------------------------------
    -- Convert Q16.16 throttle [0.0, 1.0] into pulse-width ticks.
    --------------------------------------------------------------------

    function q16_to_ticks(
        q16_val : std_logic_vector(31 downto 0)
    ) return integer is

        variable val_int     : integer;
        variable throttle_us : integer;

    begin

        val_int := to_integer(signed(q16_val));

        -- Clamp Q16.16 to [0.0, 1.0].
        if val_int < 0 then
            val_int := 0;
        elsif val_int > 65536 then
            val_int := 65536;
        end if;

        -- Linear mapping:
        -- 0.0 -> minimum pulse width
        -- 1.0 -> maximum allowed pulse width.
        throttle_us :=
            MIN_ALLOWED_MOTOR_US
            + (val_int * (
                MAX_ALLOWED_MOTOR_US - MIN_ALLOWED_MOTOR_US
            )) / 65536;

        if throttle_us < MIN_ALLOWED_MOTOR_US then
            throttle_us := MIN_ALLOWED_MOTOR_US;
        elsif throttle_us > MAX_ALLOWED_MOTOR_US then
            throttle_us := MAX_ALLOWED_MOTOR_US;
        end if;

        return throttle_us * TICKS_PER_US;

    end function;


begin


    ready <= '1' when state = S_IDLE else '0';

    s_axis_tready <= '1'
        when state = S_IDLE and e_stop = '0'
        else '0';


    pwm_enabled <= true when (state = S_ARM_DELAY or state = S_IDLE) else false;



    process(clk)
    begin

        if rising_edge(clk) then

            if rst = '0' then

                state <= S_UNINIT;
                timer <= 0;

                m1_ticks <= MIN_TICKS;
                m2_ticks <= MIN_TICKS;
                m3_ticks <= MIN_TICKS;
                m4_ticks <= MIN_TICKS;

            else

                case state is

                    when S_UNINIT =>

                        m1_ticks <= MIN_TICKS;
                        m2_ticks <= MIN_TICKS;
                        m3_ticks <= MIN_TICKS;
                        m4_ticks <= MIN_TICKS;

                        timer <= 0;

                        if e_stop = '1' then
                            state <= S_ESTOP;
                        elsif start_init = '1' then
                            timer <= 0;
                            state <= S_ARM_DELAY;
                        end if;


                    when S_ARM_DELAY =>

                        m1_ticks <= MIN_TICKS;
                        m2_ticks <= MIN_TICKS;
                        m3_ticks <= MIN_TICKS;
                        m4_ticks <= MIN_TICKS;

                        if e_stop = '1' then
                            state <= S_ESTOP;
                            timer <= 0;
                        elsif timer >= ARM_DELAY_TICKS - 1 then
                            timer <= 0;
                            state <= S_IDLE;
                        else
                            timer <= timer + 1;
                        end if;


                    ----------------------------------------------------
                    -- READY / NORMAL OPERATION
                    ----------------------------------------------------

                    when S_IDLE =>

                        if e_stop = '1' then

                            m1_ticks <= MIN_TICKS;
                            m2_ticks <= MIN_TICKS;
                            m3_ticks <= MIN_TICKS;
                            m4_ticks <= MIN_TICKS;

                            state <= S_ESTOP;

                        elsif s_axis_tvalid = '1' then

                            m1_ticks <= q16_to_ticks(
                                s_axis_tdata(31 downto 0)
                            );

                            m2_ticks <= q16_to_ticks(
                                s_axis_tdata(63 downto 32)
                            );

                            m3_ticks <= q16_to_ticks(
                                s_axis_tdata(95 downto 64)
                            );

                            m4_ticks <= q16_to_ticks(
                                s_axis_tdata(127 downto 96)
                            );

                        end if;


                    ----------------------------------------------------
                    -- EMERGENCY STOP
                    ----------------------------------------------------

                    when S_ESTOP =>

                        m1_ticks <= MIN_TICKS;
                        m2_ticks <= MIN_TICKS;
                        m3_ticks <= MIN_TICKS;
                        m4_ticks <= MIN_TICKS;

                        timer <= 0;

                        if e_stop = '0' then
                            state <= S_UNINIT;
                        end if;


                end case;

            end if;

        end if;

    end process;


    --------------------------------------------------------------------
    -- Hardware PWM generator
    -- Gated by pwm_enabled so pulses are only outputted during
    -- S_ARM_DELAY and S_IDLE states.
    --------------------------------------------------------------------

    process(clk)
    begin

        if rising_edge(clk) then

            if rst = '0' then
                pwm_counter <= 0;
                motor_pins  <= (others => '0');

            else
                if pwm_counter = PERIOD_TICKS - 1 then
                    pwm_counter <= 0;
                else
                    pwm_counter <= pwm_counter + 1;

                end if;


                if pwm_enabled and (pwm_counter < m1_ticks) then
                    motor_pins(0) <= '1';
                else
                    motor_pins(0) <= '0';
                end if;


                if pwm_enabled and (pwm_counter < m2_ticks) then
                    motor_pins(1) <= '1';
                else
                    motor_pins(1) <= '0';
                end if;


                if pwm_enabled and (pwm_counter < m3_ticks) then
                    motor_pins(2) <= '1';
                else
                    motor_pins(2) <= '0';
                end if;


                if pwm_enabled and (pwm_counter < m4_ticks) then
                    motor_pins(3) <= '1';
                else
                    motor_pins(3) <= '0';
                end if;

            end if;

        end if;

    end process;

end architecture rtl;