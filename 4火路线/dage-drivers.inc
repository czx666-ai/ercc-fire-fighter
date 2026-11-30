/* AT89S52 wheel PWM and MPU6050 driver from the 大哥 servo calibration. */
static const __code unsigned char sensor_addr = 0x68;

static unsigned int timer_read(void)
{
    unsigned char high, low;
    do {
        high = TH2;
        low = TL2;
    } while (high != TH2);
    return ((unsigned int)high << 8) | low;
}
/* Timer is loaded before rising edge. Timer count is not measured pin width.
 * Identical instruction sequence for both wheels. UART never runs in pulse. */
static void pulse_l(unsigned int reload) __naked {
 reload;
 __asm
 clr _TR0
 clr _TF0
 mov _TH0,dph
 mov _TL0,dpl
 setb _P0_2
 setb _TR0
 00001$:
 jnb _TF0,00001$
 clr _P0_2
 clr _TR0
 ret
 __endasm;
}
static void pulse_r(unsigned int reload) __naked {
 reload;
 __asm
 clr _TR0
 clr _TF0
 mov _TH0,dph
 mov _TL0,dpl
 setb _P1_4
 setb _TR0
 00002$:
 jnb _TF0,00002$
 clr _P1_4
 clr _TR0
 ret
 __endasm;
}

static void i2c_delay(void)
{
    NOP(); NOP(); NOP(); NOP(); NOP();
}

static void i2c_start(void)
{
    MPU_SDA = 1;
    MPU_SCL = 1;
    i2c_delay();
    MPU_SDA = 0;
    i2c_delay();
    MPU_SCL = 0;
    i2c_delay();
}

static void i2c_stop(void)
{
    MPU_SDA = 0;
    i2c_delay();
    MPU_SCL = 1;
    i2c_delay();
    MPU_SDA = 1;
    i2c_delay();
}

/* Return 0 when the slave ACKs, 1 on NACK. */
static unsigned char i2c_write_byte(unsigned char value)
{
    unsigned char i;
    unsigned char ack;

    for (i = 0; i < 8U; i++) {
        MPU_SDA = (value & 0x80U) ? 1 : 0;
        i2c_delay();
        MPU_SCL = 1;
        i2c_delay();
        MPU_SCL = 0;
        i2c_delay();
        value <<= 1;
    }

    MPU_SDA = 1;          /* release SDA and read ACK */
    i2c_delay();
    MPU_SCL = 1;
    i2c_delay();
    ack = (unsigned char)MPU_SDA;
    MPU_SCL = 0;
    i2c_delay();
    return ack;
}

/* ack=1: master sends ACK for another byte; ack=0: NACK for the last byte. */
static unsigned char i2c_read_byte(unsigned char ack)
{
    unsigned char i;
    unsigned char value = 0;

    MPU_SDA = 1;
    for (i = 0; i < 8U; i++) {
        value <<= 1;
        MPU_SCL = 1;
        i2c_delay();
        value |= (unsigned char)MPU_SDA;
        MPU_SCL = 0;
        i2c_delay();
    }

    MPU_SDA = ack ? 0 : 1;
    i2c_delay();
    MPU_SCL = 1;
    i2c_delay();
    MPU_SCL = 0;
    i2c_delay();
    MPU_SDA = 1;
    return value;
}

static unsigned char mpu_write_reg(unsigned char reg, unsigned char value)
{
    unsigned char bad = 0;

    i2c_start();
    bad |= i2c_write_byte((unsigned char)(sensor_addr << 1));
    bad |= i2c_write_byte(reg);
    bad |= i2c_write_byte(value);
    i2c_stop();
    return bad;
}

static unsigned char mpu_read_regs(unsigned char reg, unsigned char *buf, unsigned char len)
{
    unsigned char i;
    unsigned char bad = 0;

    i2c_start();
    bad |= i2c_write_byte((unsigned char)(sensor_addr << 1));
    bad |= i2c_write_byte(reg);
    i2c_start();
    bad |= i2c_write_byte((unsigned char)((sensor_addr << 1) | 1U));

    for (i = 0; i < len; i++) {
        buf[i] = i2c_read_byte((unsigned char)(i + 1U < len));
    }

    i2c_stop();
    return bad;
}
