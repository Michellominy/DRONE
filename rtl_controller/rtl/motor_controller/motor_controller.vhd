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
    -- Throttle to pulse-width pipeline (one register per step, so that
    -- each step fits in one clock period)
    --   stage 1: clamp Q16.16 throttle to [0.0, 1.0]
    --   stage 2: multiply by the allowed pulse-width range
    --   stage 3: divide by 65536 and add the minimum -> mX_ticks
    --------------------------------------------------------------------

    constant MIN_ALLOWED_TICKS : integer :=
        MIN_ALLOWED_MOTOR_US * TICKS_PER_US;

    constant RANGE_TICKS : integer :=
        (MAX_ALLOWED_MOTOR_US - MIN_ALLOWED_MOTOR_US) * TICKS_PER_US;

    type throttle_array_t is array (0 to 3) of unsigned(16 downto 0);
    type product_array_t  is array (0 to 3) of unsigned(34 downto 0);

    signal throttle_s1 : throttle_array_t := (others => (others => '0'));
    signal product_s2  : product_array_t  := (others => (others => '0'));
    signal valid_s1    : std_logic := '0';
    signal valid_s2    : std_logic := '0';


    --------------------------------------------------------------------
    -- Pulse widths used by the PWM. Loaded only at the start of a PWM
    -- period so that a pulse can never change while it is being sent.
    --------------------------------------------------------------------

    signal m1_active : integer range 0 to PERIOD_TICKS := MIN_TICKS;
    signal m2_active : integer range 0 to PERIOD_TICKS := MIN_TICKS;
    signal m3_active : integer range 0 to PERIOD_TICKS := MIN_TICKS;
    signal m4_active : integer range 0 to PERIOD_TICKS := MIN_TICKS;


    function clamp_throttle(
        q16_val : std_logic_vector(31 downto 0)
    ) return unsigned is
    begin

        if q16_val(31) = '1' then
            return to_unsigned(0, 17);
        elsif unsigned(q16_val(30 downto 16)) /= 0 then
            return to_unsigned(65536, 17);
        else
            return unsigned('0' & q16_val(15 downto 0));
        end if;

    end function;


    function product_to_ticks(
        product : unsigned(34 downto 0)
    ) return integer is
    begin
        return MIN_ALLOWED_TICKS + to_integer(product(34 downto 16));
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

                valid_s1 <= '0';
                valid_s2 <= '0';

                m1_ticks <= MIN_TICKS;
                m2_ticks <= MIN_TICKS;
                m3_ticks <= MIN_TICKS;
                m4_ticks <= MIN_TICKS;

            else

                -- Empty the pipeline unless S_IDLE fills it below
                valid_s1 <= '0';
                valid_s2 <= '0';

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

                        else

                            -- Stage 1
                            valid_s1 <= s_axis_tvalid;
                            for i in 0 to 3 loop
                                throttle_s1(i) <= clamp_throttle(
                                    s_axis_tdata(32*i + 31 downto 32*i)
                                );
                            end loop;

                            -- Stage 2
                            valid_s2 <= valid_s1;
                            for i in 0 to 3 loop
                                product_s2(i) <= throttle_s1(i) * to_unsigned(RANGE_TICKS, 18);
                            end loop;

                            -- Stage 3
                            if valid_s2 = '1' then
                                m1_ticks <= product_to_ticks(product_s2(0));
                                m2_ticks <= product_to_ticks(product_s2(1));
                                m3_ticks <= product_to_ticks(product_s2(2));
                                m4_ticks <= product_to_ticks(product_s2(3));
                            end if;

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

                m1_active <= MIN_TICKS;
                m2_active <= MIN_TICKS;
                m3_active <= MIN_TICKS;
                m4_active <= MIN_TICKS;

            else
                if pwm_counter = PERIOD_TICKS - 1 then
                    pwm_counter <= 0;

                    m1_active <= m1_ticks;
                    m2_active <= m2_ticks;
                    m3_active <= m3_ticks;
                    m4_active <= m4_ticks;
                else
                    pwm_counter <= pwm_counter + 1;

                end if;


                if pwm_enabled and (pwm_counter < m1_active) then
                    motor_pins(0) <= '1';
                else
                    motor_pins(0) <= '0';
                end if;


                if pwm_enabled and (pwm_counter < m2_active) then
                    motor_pins(1) <= '1';
                else
                    motor_pins(1) <= '0';
                end if;


                if pwm_enabled and (pwm_counter < m3_active) then
                    motor_pins(2) <= '1';
                else
                    motor_pins(2) <= '0';
                end if;


                if pwm_enabled and (pwm_counter < m4_active) then
                    motor_pins(3) <= '1';
                else
                    motor_pins(3) <= '0';
                end if;

            end if;

        end if;

    end process;

end architecture rtl;