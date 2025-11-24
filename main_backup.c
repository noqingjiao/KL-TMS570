#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "HL_sys_common.h"
#include "HL_system.h"
#include "HL_sci.h"
#include "HL_gio.h"
#include "HL_rti.h"
#include "sci_printf.h"
#include "HL_het.h"

//#include "main.h"


#define KEY1            gioGetBit(gioPORTA, 7)


unsigned int  GL_RTI_CNT = 0;
char   GL_DOG_VAL = 0x00;

void rtiNotification(rtiBASE_t *rtiREG, uint32 notification)
{
/*  enter user code between the USER CODE BEGIN and USER CODE END. */
    GL_RTI_CNT++; //compare0 1ms ¿€º”

    if(0x00 == (GL_RTI_CNT%1000))//
    {
        /*
        GL_DOG_VAL = (~(GL_DOG_VAL))&0x01;
        gioSetBit(gioPORTA, 1, GL_DOG_VAL);
        */
        gioToggleBit(hetPORT1, 0); //Œππ∑ 1s
        gioToggleBit(hetPORT1, 5);
        sci_printf("\r\n 111111111111 \r\n");
        GL_RTI_CNT = 0;
    }
}

void main(void)
{

    rtiInit();
    gioInit();
    hetInit();
    sciInit();

    sci_printf("\r\n Start \r\n");
    sci_printf("\r\n Start \r\n");

    /* Set high end timer GIO port hetPort pin direction to all output */
    gioSetDirection(hetPORT1, 0xFFFFFFFF);

    /* Enable RTI Compare 0 interrupt notification */
    rtiEnableNotification(rtiREG1,rtiNOTIFICATION_COMPARE0);
    sci_printf("\r\n rtiEnableNotification() ---- 0000\r\n");

    /* Enable IRQ - Clear I flag in CPS register */
    /* Note: This is usually done by the OS or in an svc dispatcher */
    _enable_IRQ_interrupt_();
    sci_printf("\r\n rtiEnableNotification() ---- 1111\r\n");

    /* Start RTI Counter Block 0 */
    rtiStartCounter(rtiREG1,rtiCOUNTER_BLOCK0);
    sci_printf("\r\n rtiEnableNotification() ---- 2222\r\n");

    while(1);

}
