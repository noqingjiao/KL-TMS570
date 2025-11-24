#include "emif_test.h"
#include "1553B_test.h"
#include "xy_euart.h"
#include "rti_delay.h"
#include "crc_check.h"
#include "main.h"

#define FLASH1_APP_ADDR         0x00180000U      // FLASH
#define MRAM1_APP_ADDR          0x60000000U      // MRAM  //濡澘瀚弳锟� 1M 閻庢稒蓱閺備線宕楅幎鑺ユ殯闁轰胶澧楀畵锟� 3M闁猴拷閹勭ゼ濞寸媴鎷� //闁哄棗鍊瑰鍌毭圭�ｎ厾妲稿ù鐙呮嫹
#define SDRAM_APP_ADDR          0x80000000U      // SDRAM
#define RAM_APP_ADDR            0x08019000U      // RAM //濡澘瀚弳锟� 100K  缂佸顑呯花顓熸媴鐠恒劍鏆�
#define MRAM1_BFLAG_ADDRESS     0x60200000U

//#define SDRAM_BASE              0x80000000//((volatile uint32_t*)0x80000000)  // SDRAM 鐠у嘲顫愰崷鏉挎絻
//#define MRAM1_BASE              0x60000000//((volatile uint32_t*)0x60000000)  // MRAM 鐠у嘲顫愰崷鏉挎絻
//#define FLASH1_BASE             0x00180000//((volatile uint32_t*)0x80000000)  // FLASH1 鐠у嘲顫愰崷鏉挎絻

#define ASYNC_CS4_BASE_ADDRESS  0x68000000
#define ASYNC_CS4_TAIL_ADDRESS  0x6BFFFFFF
#define MEM_DATA_LEN            1024*150 //300k

//#define SCI_REG             sciREG1          // 閻庤鐭粻锟� sci 缂佹棏鍨拌ぐ娑氾拷闈涘閻°劑宕抽敓锟�
uint32_t glog = 0; // 0 : dis log; 1: enable log
uint32_t g_status = 0;

void cmd_pri(void)
{

    sci_printf("\r\n  [ w [OFFSET] [DATA] ]   to write FPGA [16bit addr]\r\n");
    sci_printf("\r\n  [ r [OFFSET] ]          to read  FPGA [16bit addr]\r\n");
    sci_printf("\r\n  [ s [OFFSET] [DATA] ]   to write FPGA [32bit addr]\r\n");
    sci_printf("\r\n  [ g [OFFSET] ]          to read  FPGA [32bit addr]\r\n");

    sci_printf("\r\n  [ W [ADDR] [DATA] ]   to write SDRAM/MRAM [32bit addr 0x80000000/0x60000000]\r\n");
    sci_printf("\r\n  [ R [ADDR] ]          to read  SDRAM/MRAM [32bit addr 0x80000000/0x60000000]\r\n");

    sci_printf("\r\n  [J 0x1]  is jump Flash1 run app \r\n");
    sci_printf("\r\n  [J 0x2]  is jump Mram   run app \r\n");
    sci_printf("\r\n  [J 0x3]  is jump SDram  run app \r\n");
    sci_printf("\r\n  [J 0x4]  is jump ram    run app \r\n");

    sci_printf("\r\n  [B 0x1]  is download file to Mram \r\n");
    sci_printf("\r\n  [B 0x2]  is download file to SDram \r\n");
    sci_printf("\r\n  [B 0x3]  is download file to ram \r\n");


    sci_printf("\r\n  M 0x600001FF 0x66006600  will write 512 bytes to MRAMs \r\n");
    sci_printf("\r\n  S 0x800001FF 0x88008800  will write 512 bytes to SDRAM \r\n");

    sci_printf("\r\n  [E r/w [offset] [data]   to read/write  1553B [16bit addr]\r\n");

}

/* USER CODE BEGIN (3) */
int run_memtest1(int end_addr, int data) {
    sci_printf("Running MRAM memory test...\r\n");
    int err_cnt = memtest(MRAM1_BASE_ADDRESS, end_addr, 1, data); // MRAM1_BASE_ADDRESS, 0x600001FF, 1, 0x66006600  [512 bytes]
    if (err_cnt > 0) {                                                    // MRAM1_BASE_ADDRESS, 0x600FFFFF, 1, 0x66006600  [1MB]
        sci_printf("failed:  %d errors\r\n", err_cnt);
        return 1;
    }
    else {
        sci_printf("passed\r\n");
        return 0;
    }
}

int run_memtest2(int end_addr, int data) {
    sci_printf("Running memory test...\r\n");
    int err_cnt = memtest(MRAM2_BASE_ADDRESS, 0x640001FF, 1, 0x77007700);
    if (err_cnt > 0) {
        sci_printf("failed:  %d errors\r\n", err_cnt);
        return 1;
    }
    else {
        sci_printf("passed\r\n");
        return 0;
    }
}

int run_memtest3(int end_addr, int data) {
    sci_printf("Running SDRAM memory test...\r\n");
    int err_cnt = memtest(SDRAM_BASE_ADDRESS, end_addr, 1, data); // SDRAM_BASE_ADDRESS, 0x800001FF, 1, 0x88008800
    if (err_cnt > 0) {
        sci_printf("\r\nfailed:  %d errors\r\n", err_cnt);
        return 1;
    }
    else {
        sci_printf("\r\npassed\r\n");
        return 0;
    }
}

void inline wait_forever() {
    while (1) ;
}

int memtest(int start_addr, int end_addr, int addr_inc, int pattern_out)
{
    const uint32_t PATTERN = pattern_out;
    const uint32_t INCREMEMNT = 0x00010001U;
    volatile uint32_t* addrPtr = (uint32_t*)start_addr;
    addrPtr+=4;
    volatile uint32_t* endAddr = (uint32_t*)end_addr;
    volatile uint32_t* statPtr = (uint32_t*)start_addr;

    uint32_t pattern = PATTERN;
    uint32_t cnt = 0;
    uint32_t errCnt = 0;
    uint32_t readVal = 0;
    uint32_t i=0;

    sci_printf("[Write] memtest()-> statPtr=0x%08X \r\n", statPtr);

    // 婵☆偓鎷烽柡灞诲劤婵悂骞�娴ｇ懓鐦归梺钘夌墢濞堟垿宕愰崗鍏夹﹂柛姘剧細鐠愶拷4闁汇劌瀚敓钘夌У閺嗭拷
    //if((*statPtr) % 4 == 0)
    {

        while (addrPtr <= endAddr) {
               if(glog)
                   sci_printf("writting [ %u ] 0x%08X to address 0x%08X\r\n", i, pattern, addrPtr);
                *addrPtr = pattern;
                pattern += INCREMEMNT;
                addrPtr+=addr_inc;

                i++;
        }
    }

    (*statPtr) = (*statPtr) + 1;
    pattern = PATTERN;
    addrPtr = (uint32_t*)start_addr;
    addrPtr+=4;

    sci_printf("[Read] Start ... 000\r\n");

//    if( MRAM1_BASE_ADDRESS == start_addr)
//    {
        for(i=0;i<0x3000000;i++); //缂佹稑顦欢鐔煎礃濞嗗繒鏆氶柟杈炬嫹
//    }
    sci_printf("[Read] Start ... 111\r\n");

    while (addrPtr <= endAddr) {
        readVal = *addrPtr;
        if (pattern == readVal){
            cnt++;
            if(glog)
                sci_printf("Reading 0x%08X, should be 0x%08X, from address 0x%08X - [success]\r\n", readVal, pattern, addrPtr);
        }
        else {
            if(glog)
                sci_printf("Reading 0x%08X, should be 0x%08X, from address 0x%08X - [failed]\r\n", readVal, pattern, addrPtr);
            errCnt++;
        }
        pattern += INCREMEMNT;
        addrPtr+=addr_inc;
    }
    return errCnt;
}

void emif_test_all( void )
{
    char rx_buffer[32] = {0,};
    char rx_data;
    uint8_t i = 0;

    memset(rx_buffer, 0x00, 32);
    do
    {
        rx_data = sciReceiveByte(UART);
        if(rx_data == '\n')
        {
            parse_string_emif(rx_buffer);

            memset(rx_buffer, 0x00, 32);
            i = 0;
        }
        else
        {
            rx_buffer[i++] = rx_data;
        }

    } while(1);
}

// 閻忓骏鎷� 32 濞达絽绉甸弳鐔煎箲椤旂厧鏅搁柛蹇嬪劜鐎垫氨锟借鑹鹃崬瀵革拷娑櫭﹢鎾锤閿燂拷
void write_to_memory(volatile uint32_t* address, uint32_t value)
{
    *address = value;
}

void jump_load_app(uint32 appxaddr)
{
    uint32 g_ulTransferAddress;

    sci_printf("\r\n--------- jump_load_app ADDR:[0x%08X] ---------\r\n", appxaddr);

    g_ulTransferAddress = (uint32_t)appxaddr;
    ((void (*)(void))g_ulTransferAddress)();    //閻犲搫鐤囧ù鍡欑矙鐎ｎ亞纰嶉柟绋挎喘閹凤拷

}

uint32_t emif_sdram_mram_read(uint32_t addr)
{
    uint32_t *fpga_ptr = (uint32_t*)addr;
    return (*fpga_ptr);
}

void emif_sdram_mram_write(uint32_t addr, uint32_t data)
{
    uint32_t *fpga_ptr = (uint32_t*)addr;
    *fpga_ptr = data;
}

uint8_t buf_rw[2048] = {0x0};

int fpga_rs422_r(uint8_t chn)
{
    int32_t len = 0;
    uint16_t chk_orig, msg_len = 0;
    uint8_t i, j;
    uint8_t buf[2048] = {0x0};

    do {
        len = euart_rxfifo_len(chn);
        if(len == 0)
        {
            sci_printf("Rx_fifo len = 0 !!!\r\n");
            break;
        }
        euart_recv(chn, buf, len); //姝ゅ嚱鏁颁篃鏄惊鐜鍙�

        sci_printf("UART[ %d ] \r\n", chn);
        hexDump("UART [r] Dump", (void *)buf, len);

    } while(0);



    return 0;
}

int fpga_rs422_w(uint8_t chn)
{
//    uint8_t buf_w[64] = {0xEB, 0x90, 0xAA, 0x55, 0x01, 0x02, 0x55, 0xAA};

    uint8_t buf_w[64] = {0xEB, 0x90, 0x01, 0x02, 0xAA, 0xAA, 0x57};

    euart_send(chn, buf_w, 7);

    hexDump("UART [w] Dump", (void *)buf_w, 7);

    return 0;
}

int fpga_rs422_rw(uint8_t chn_r, uint8_t chn_w, uint8_t flag)
{
    int32_t len = 0;
    uint16_t chk_orig, msg_len = 0;
    uint8_t i, j;
    uint8_t buf[2048] = {0x0};

   // memset(buf_rw, 0, sizeof(buf_rw));
    sci_printf("flag=%d \r\n", flag);

    do {
        len = euart_rxfifo_len(chn_r);
        if(len == 0)
        {
            sci_printf("Rx_fifo len = 0 !!!\r\n");
            break;
        }
        len = euart_recv(chn_r, buf, 2048);
    } while(0);

    hexDump("UART [r] Dump", (void *)buf, len);

    if(flag)
    {
        sci_printf("UartSend chn[%d] %d\r\n", chn_w, len);
        //if(4 == chn_w)
        //    fpga_send(chn_w, buf, len); // FPGA <-> MCU 内部通讯还是使用之前的架构
        //else
            euart_send(chn_w, buf, len);
    }
    else
    {
        sci_printf("Fpga Qv write closed\r\n");
        //fpga_qv_test(buf, len);
    }
    return 0;
}

int fpga_rs422_lookback(uint8_t chn)
{
//    uint8_t buf_w[64] = {0xEB, 0x90, 0xAA, 0x55, 0x01, 0x02, 0x55};
    uint8_t buf_w[64] = {0xEB, 0x90, 0x01, 0x02, 0xAA, 0xAA, 0x57};

    uint8_t buf_r[64] = {0x0};
    uint32_t i = 0;
    int32_t len = 0;

    sci_printf("===== CHN = [%x] =====\r\n", chn);


    euart_send(chn, buf_w, 7);


    hexDump("UART [w] Dump", (void *)buf_w, 7);

//    for(i=0;i<0x500000;i++);
#if 0
    do {
        len = euart_rxfifo_len(chn);
        if(len == 0)
        {
            sci_printf("[fpga_rs422_lookback] Rx_fifo len = 0 !!!\r\n");
            break;
        }
        len = euart_recv(chn, buf_r, len);
    } while(0);

#else
    len =  euart_recv(chn, buf_r, 44);
    sci_printf("===== Len = [%d] =====\r\n", len);

#endif
    hexDump("UART [r] Dump", (void *)buf_r, len);

    return 0;
}


uint16_t emif_fpga_read_test(uint32_t addr, uint8_t flag, int addr_flag)
{
#if 0
    uint16_t *fpga_ptr = (uint16_t*)(FPGA_BASE_ADDR + ((addr_flag == 1)?(0x10000 << 3) : (0) ));
#else
    uint16_t *fpga_ptr = (uint16_t*)(FPGA_BASE_ADDR + ((addr_flag == 1)?(0x50000 << 2) : (0) ));
#endif

    switch(flag)
    {
        case 'L':
            fpga_ptr = fpga_ptr + (addr << 1);
            break;

        case 'R':
            fpga_ptr = fpga_ptr + (addr >> 1); //缁涘鎮撴禍锟� (uint16_t*)(FPGA_BASE_ADDR + addr); //閻╁瓨甯存禒銉ョ摟閼哄倸浜哥粔锟�
            break;

        case 'A':
           // fpga_ptr = fpga_ptr + addr;
            fpga_ptr = fpga_ptr + (addr << 2);
            break;
    }
    sci_printf("READ FROM EMIF ADDR:0x%08X flag=%c addr_flag=%d\r\n", fpga_ptr, flag, addr_flag);
    //sci_printf("VAL IS:0x%04X \r\n", (*fpga_ptr));
    return (*fpga_ptr);
}

void emif_fpga_write_test(uint32_t addr, uint16_t data, uint8_t flag, int addr_flag) //32閸︽澘娼冮敍锟�16娴ｅ秵鏆熼幑锟�
{
#if 0
    uint16_t *fpga_ptr = (uint16_t*)(FPGA_BASE_ADDR + ((addr_flag == 1)?(0x10000 << 3) : (0) ));
#else
    uint16_t *fpga_ptr = (uint16_t*)(FPGA_BASE_ADDR + ((addr_flag == 1)?(0x50000 << 2) : (0) ));
#endif
    switch(flag)
    {
        case 'L': //閻㈠灚锟窖傛 FPGA 婢跺洣鍞�, Emif A0 閸︽澘娼� 鏉╃偞甯撮崚锟� MCU A0
            fpga_ptr = fpga_ptr + (addr << 1);//0x10 -> 0x40
            break;

        case 'R':
            fpga_ptr = fpga_ptr + (addr >> 1); //缁涘鎮撴禍锟� (uint16_t*)(FPGA_BASE_ADDR + addr); //閻╁瓨甯存禒銉ョ摟閼哄倸浜哥粔锟�
            break;

        case 'A': //閻㈠灚锟窖傛 FPGA閵嗘��3000閵嗭拷 娑撹鍞�, Emif A0 閸︽澘娼冪痪鎸庣梾閺堝濞囬悽锟�, A1 鏉╃偞甯撮崚锟� MCU 閻拷 A0
           // fpga_ptr = fpga_ptr + addr;
            fpga_ptr = fpga_ptr + (addr << 2);
            break;

        default:
            break;
    }

    sci_printf("WRITE TO EMIF ADDR:0x%08X  0x%08X flag=%c addr_flag=%d\r\n", fpga_ptr, addr, flag, addr_flag);
    *fpga_ptr = data;
}

void emif_1553B_rw_test(uint8_t rw_flag, int rm_flag, uint32_t addr, uint16_t val)
{
    uint16_t data = 0xFFFF;

    switch(rw_flag)
    {
        case 'r':
            if(1 == rm_flag) // m
                addr = MEM_BASE_ADDR + addr;

            data = 0xFFFF;
            data = emif_1553B_read(addr);
            sci_printf("Data = %04X\r\n", data);
            break;

        case 'w':
            if(1 == rm_flag) // m
                addr = MEM_BASE_ADDR + addr;

            emif_1553B_write(addr, val);
            break;

        default:
            break;
    }
}

void fpga_uart_test(char uart_rw, uint32_t chn, uint32_t chn_w, uint32_t flag)
{
//    uint8 cmd = 0;

    switch(uart_rw)
    {
        case 'r':
            sci_printf("Read From [UART%d]\r\n", chn);
            fpga_rs422_r(chn);
            break;

        case 'w':
            sci_printf("Write To [UART%d]\r\n", chn);
            fpga_rs422_w(chn);
            break;

        case 'l':
            sci_printf("UART LookBack [UART%d]\r\n", chn);
           // for(cmd = 0; cmd < 4; cmd++)
                fpga_rs422_lookback(chn);
            break;
        case 'f':
            sci_printf("UART RW Test [[R]UART%d [W]UART%d] flag[%d]\r\n", chn, chn_w, flag);
            fpga_rs422_rw(chn, chn_w, flag);
            break;

        default:
            break;
    }
}

/**
  * @brief  Print a character on the HyperTerminal
  * @param  c: The character to be printed
  * @retval None
  */
int UART_getChar(sciBASE_t *sci, uint32_t timeout)
{
      char c;
      while (timeout-- > 0)
      {
          if ((sci->FLR & SCI_RX_INT) != 0)
          {
             c = (char)sci->RD;
             return c;
          }
      }
      return (-1);
}

//閺堫剙婀存稉鎻掑經閸楀洨楠�
void download2update(uint32 appxaddr, uint8_t chn, uint32_t total_len)
{
    int count = 0;
    int addr_add = 1;
    int byte = -1;    //濞戞挻褰冭ぐ娑㈠极閻楀牆绁�
    uint32_t temp = 0; // 闁烩偓鍔嬬花顒傦拷娑櫭崑宥夊箳閵夛附鏆柛鎺撳濞堬拷 32 濞达絽绉甸弳鐔煎箲閿燂拷
    uint8_t byte_count = 0; // 閻犱焦婢樼紞宥咁啅閸欏澶嶉柡锟介崜浣圭暠閻庢稒顨夋俊顓㈠极閿燂拷
//    volatile uint32_t* addrPtr = (uint32_t*)MRAM1_APP_ADDR;
    volatile uint32_t* addrPtr = (uint32_t*)appxaddr;

    uint8_t str[5] = {0};
    uint8_t write_flag = 0;
    uint32_t i = 0;

    while(1)
    {
        byte =  UART_getChar(UART, WAIT_TIMEOUT);
        //sci_printf("%X ", byte);
#if 1
        if(byte < 0)
        {
            sci_printf("Data is null !!!\n");

            if(byte_count > 0)
            {
                //闁告劖鐟ラ崣鍡涘礈閳猴拷缁楀懏绋夊鍫濆枙 4bytes 闁汇劌瀚弳鐔煎箲閿燂拷
                //for(i=0; i<byte_count; i++)
                //    sci_printf("Write Data[%d] is 0x%02X\n", i, str[i]);
                temp = ((uint32_t)str[0] << 24) | ((uint32_t)str[1] << 16) | ((uint32_t)str[2] << 8) | (uint32_t)str[3];//濠㈠爢鍜佷紓
                //temp = ((uint32_t)str[3] << 24) | ((uint32_t)str[2] << 16) | ((uint32_t)str[1] << 8) | (uint32_t)str[0];

                write_to_memory(addrPtr, temp); // 閻忓骏鎷� temp 闁汇劌瀚敓鐣屽帶閸熸捇宕楅妷銉ユ暥閻庢稒锚濠�鎾锤閿燂拷

                temp = 0; // 闂佹彃绉堕悿锟� temp
                byte_count = 0; // 闂佹彃绉堕悿鍡欙拷娑欘殙婵☆厾鎷嬮埄鍐╂
                memset(str, 0, sizeof(str));
            #if 1
                //For to test, 闁哄被鍎冲﹢鍛村嫉閿熶粙宕ユ惔婵堢憹閻℃帪鎷� 4bytes 闁汇劌瀚弳鐔煎箲閿燂拷
                temp = *addrPtr;
                sci_printf("[3]Writw Data is 0x%08X  Addr is 0x%08X\n", temp, addrPtr);//婵烇綀顕ф慨鐐烘儍閸曨剙鈪甸柛妤咁暒缁辨媽銇愰崡鐐存儥闁告艾閰ｅ浼村箳閵夛附鏆柡浣哄瀹撲線鎯冮崟顐ゆ殮闁轰礁鐡ㄩ敓鏂ゆ嫹
            #endif
                addrPtr+=addr_add; // 闁告劕鎳庨悺銊╁捶閺夋寧绲婚梺顐ｅ笒椤わ拷, 婵烇綀顕ф慨鐐差潰閵堝拋妲遍柨娑樼焸濡茶顫㈤姀锝囨閻犲洦娲樺鍌炲箮婵犲喚鍔冨璺哄濠�鎾锤閿熶粙鎯冮崟顒佹闁硅鍠涢々顐︽儎閺嶃劌绔撮柨娑樼焸閿熺晫濮甸崹姘▔閿熶粙鎯勯弶鎴濇锭闁哄嫸鎷� 4bytes 闁汇劌瀚弳鐔煎箲椤曞棛绀夐柡鍌烇拷娑氣敀婵炴潙顑堥惁顖炲汲閸屾稒顦ч柛蹇撶墛閸у﹪宕濋敓锟�

                break; //闁轰胶澧楀畵浣瑰閻樿櫣缈婚悗鐧告嫹 閻犲搫鍟块崵顓烆嚗椤忓棗绠氶柨娑樼焸濡茶顫㈤姀鐘冲嬀闁秆嶆嫹濞戞搫鎷烽柣鈺侇嚟閻ゎ噣宕濋敓锟�, 闁哄倿锟芥稓鈹掓繛鏉戭儓閻︼拷 闁哄棗鍊瑰锟� 婵炲鍔戦崳鎾箳閿燂拷
            }
            else
            {
                if( 1 == write_flag)//闁告劖鐟ㄧ换鍐晬鐏炲�熷珯濞戞挻姊瑰Σ锟� 4bytes 闁轰礁鐡ㄩ弳鐔煎磹閿燂拷,闁规亽鍎查弫瑙勭▔閹绘帒缍撻柡浣哄瀹撲胶鎼鹃崨顔筋槯婵炲备鍓濆﹢渚�寮悧鍫濈ウ濞存粣鎷�
                {
                    temp = *addrPtr;
                    sci_printf("[4]Writw Data is 0x%08X  Addr is 0x%08X\n", temp, addrPtr);//婵烇綀顕ф慨鐐烘儍閸曨剙鈪甸柛妤咁暒缁辨媽銇愰崡鐐存儥闁告艾閰ｅ浼村箳閵夛附鏆柡浣哄瀹撲線鎯冮崟顐ゆ殮闁轰礁鐡ㄩ敓鏂ゆ嫹
                    break; //闁轰胶澧楀畵浣瑰閻樿櫣缈婚悗鐧告嫹 閻犲搫鍟块崵顓烆嚗椤忓棗绠氶柨娑樼焸濡茶顫㈤姀鐘冲嬀闁秆嶆嫹濞戞搫鎷烽柣鈺侇嚟閻ゎ噣宕濋敓锟�, 闁哄倿锟芥稓鈹掓繛鏉戭儓閻︼拷 闁哄棗鍊瑰锟� 婵炲鍔戦崳鎾箳閿燂拷
                }
            }
        }
        else
        {
            str[byte_count] = byte;
            byte_count++; // 濠⒀呭仜婵偟锟芥稒顨夋俊顓犳媼閳╁啯娈�
            //sci_printf("Write Data is 0x%02X\n", byte);

            if (byte_count == 4)
            {
                //闁哄被鍎冲﹢锟� bin 闁哄倸娲ｅ▎锟� 闁告粣鎷� Flash 閻犲洩顕цぐ鍥礄閻戞ɑ闄嶉柣銊ュ閺嗙喖骞戦锟介妴搴㈡償韫囨梹笑濞戞搫鎷烽柤宄邦嚟濞堟垿鏁嶇仦鐐暞闁哄啯婀规繛鍥偨閵娿劎绠瑰☉鎿勬嫹 濡ゅ倹眉缂嶅棙鎷呭鍛剨缂佸鎷� 閻庢稒蓱閺嗙喖骞戦敓锟�
                temp = ((uint32_t)str[0] << 24) | ((uint32_t)str[1] << 16) | ((uint32_t)str[2] << 8) | (uint32_t)str[3];
                //temp = ((uint32_t)str[3] << 24) | ((uint32_t)str[2] << 16) | ((uint32_t)str[1] << 8) | (uint32_t)str[0];

                //sci_printf("Write Data is 0x%08X\n", temp);
                write_to_memory(addrPtr, temp); // 閻忓骏鎷� temp 闁汇劌瀚敓鐣屽帶閸熸捇宕楅妷銉ユ暥閻庢稒锚濠�鎾锤閿燂拷

                //for(i=0; i<byte_count; i++)
                //    sci_printf("Write Data[%d] is 0x%02X\n", i, str[i]);
                addrPtr+=addr_add; // 闁告劕鎳庨悺銊╁捶閺夋寧绲婚梺顐ｅ笒椤わ拷

//                    sci_printf("Writw Data is 0x%08X  Addr is 0x%08X\n", temp, addrPtr);//婵烇綀顕ф慨鐐烘儍閸曨剙鈪甸柛妤咁暒缁辨媽銇愰崡鐐存儥闁告艾閰ｅ浼村箳閵夛附鏆柡浣哄瀹撲線鎯冮崟顐ゆ殮闁轰礁鐡ㄩ敓鏂ゆ嫹

                temp = 0; // 闂佹彃绉堕悿锟� temp
                byte_count = 0; // 闂佹彃绉堕悿鍡欙拷娑欘殙婵☆厾鎷嬮埄鍐╂
                write_flag = 1;
                memset(str, 0, sizeof(str));
            }
        }
#endif
    }

   for(i=0;i<0x5000000;i++);

   sci_printf("Writw Data is End\n");//婵烇綀顕ф慨鐐烘儍閸曨剙鈪甸柛妤咁暒缁辨媽銇愰崡鐐存儥闁告艾閰ｅ浼村箳閵夛附鏆柡浣哄瀹撲線鎯冮崟顐ゆ殮闁轰礁鐡ㄩ敓鏂ゆ嫹

   cmd_pri();

   return ;
}

int parse_string_emif(const char *buffer)
{
    char oper, operand1 = buffer[0];
    char uart_rw;
    uint16_t data_16;
    uint16_t r_data_16;
    uint32_t addr_16;
    uint32_t addr_32, data_32;
    uint32_t chn, chn_w, total_len, i, qv_flag=1;
    uint8_t flag, rm_flag;
    int addr_flag = 0;

    volatile uint32_t* sdram_base = (uint32_t*)SDRAM_BASE;
    volatile uint32_t* mram1_base = (uint32_t*)MRAM1_BASE;
    volatile uint32_t* flash1_base = (uint32_t*)FLASH1_BASE;

    uint16_t crc_sdram_result=0x0000, crc_mram_result=0x0000, crc_flash_result=0x0000;

    switch(operand1)
    {
        //16 bit addr emif:FPGA
        case 'w':
            data_16 = 0xFFFF;
            sscanf(buffer,"%c 0x%x 0x%hx %c %d", &oper, &addr_16, &data_16, &flag, &addr_flag); // w 0x10 0xFFFF L/R/A
            //emif_fpga_write(addr_16, data_16);
            emif_fpga_write_test(addr_16, data_16, flag, addr_flag);
            sci_printf("WRITE TO FPGA REG:0x%06X, DATA:0x%04X\r\n", addr_16, data_16);
            break;
        case 'r':
            r_data_16 = 0xFFFF;
            sscanf(buffer,"%c 0x%x %c %d", &oper, &addr_16, &flag, &addr_flag); // r 0x10 L/R/A
            //data_16 = emif_fpga_read(addr_16);
            r_data_16 = emif_fpga_read_test(addr_16, flag, addr_flag);
            sci_printf("READ FROM FPGA REG:0x%06X, DATA:0x%04X\r\n", addr_16, r_data_16);
            break;

        //1553B
        case 'E':
            data_16 = 0xFFFF;
            sscanf(buffer,"%c %c %d 0x%x 0x%hx", &oper, &flag, &addr_flag, &addr_16, &data_16); // w 0x10 0xFFFF L/R/A
            emif_1553B_rw_test(flag, addr_flag, addr_16, data_16);
            break;

        case 's':
            sscanf(buffer,"%c 0x%x 0x%x", &oper, &addr_32, &data_32);
            emif_fpga_32_write(addr_32, data_32);
            sci_printf("WRITE TO  0x%06X, DATA:0x%08X\r\n", addr_32, data_32);
            break;
        case 'g':
            sscanf(buffer,"%c 0x%x", &oper, &addr_32);
            data_32 = emif_fpga_32_read(addr_32);
            sci_printf("READ FROM 0x%06X, DATA:0x%08X\r\n", addr_32, data_32);
            break;

        //32 bit addr emif:FPGA
        case 'W':
            sscanf(buffer,"%c 0x%x 0x%x", &oper, &addr_32, &data_32);
            emif_sdram_mram_write(addr_32, data_32);
            sci_printf("WRITE TO  0x%08X, DATA:0x%08X\r\n", addr_32, data_32);
            break;
        case 'R':
            sscanf(buffer,"%c 0x%x", &oper, &addr_32);
            data_32 = emif_sdram_mram_read(addr_32);
            sci_printf("READ FROM 0x%08X, DATA:0x%08X\r\n", addr_32, data_32);
            break;

        case 'H':
            sscanf(buffer,"%c %d", &oper, &chn);
            sci_printf("\r\n chn == %x  %d\r\n", chn, chn);
            fpga_rs422_r(chn);
            break;

        case 'M':
            sscanf(buffer,"%c 0x%x 0x%x", &oper, &addr_32, &data_32);
            run_memtest1(addr_32, data_32);
            break;
        case 'S':
            sscanf(buffer,"%c 0x%x 0x%x", &oper, &addr_32, &data_32);
            run_memtest3(addr_32, data_32);
            break;

        case 'J':
            total_len = 0;
            crc_sdram_result=0x0000, crc_mram_result=0x0000, crc_flash_result=0x0000;

            sscanf(buffer,"%c 0x%x %d", &oper, &addr_32, &total_len);
            if(total_len<=0)
            {
                sci_printf("\r\n---------Input Data Len <= 0 ---------\r\n");
                break;
            }

            if(0x1 == addr_32)
            {
                sci_printf("\r\n--------- Copy Flash Bank1 [0x%08X] Data to Sdram [0x%08X] ---------\r\n", FLASH1_BASE, SDRAM_APP_ADDR);
/*
                //crc mram data
                crc_flash_result = crc16_emif_unaligned(flash1_base, total_len);
                sci_printf("\r\n crc_flash_result[0x%04X] \r\n", crc_flash_result);
                for(i=0;i<0x100000;i++);

                //cpoy data
                copy_unaligned_data(mram1_base, sdram_base, total_len);
                //memcpy((void *)sdram_base,(void *) flash1_base, MEM_DATA_LEN);

                //crc sdram data
                crc_sdram_result = crc16_emif_unaligned(sdram_base, total_len);
                sci_printf("\r\n crc_sdram_result[0x%04X] \r\n", crc_sdram_result);

                if(crc_mram_result == crc_sdram_result)
                {
                    for(i=0;i<0x100000;i++);
                    jump_load_app(SDRAM_APP_ADDR);
                }
                else
                {
                    sci_printf("\r\n CRC ERROR crc_mram_result[0x%04X] crc_sdram_result[0x%04X]\r\n");
                }
*/

                sci_printf("Flash1_App_AddrPtr VAL=0x%08X \r\n", *flash1_base);
                sci_printf("Flash1_App_AddrPtr VAL=0x%08X \r\n", *(flash1_base+1));

                //cpoy data
                copy_unaligned_data(flash1_base, sdram_base, total_len);
                for(i=0;i<0x5000000;i++);

                if(check_data(flash1_base, sdram_base, total_len))//娑撳秹娓剁憰锟� 鐠侊紕鐣� CRC閿涘瞼娲块幒銉︽殶閹诡喖顕В锟�
                {
                    sci_printf("==== Check Success !!! ==== \r\n");
                    jump_load_app(SDRAM_APP_ADDR);
                }
                else
                {
                    sci_printf("\r\n CRC ERROR [Flash]->[Sdram]\r\n");
                }
            }
            else if(0x2 == addr_32)
            {
                sci_printf("\r\n--------- Copy Mram1 [0x%08X] Data to Sdram [0x%08X] ---------\r\n", MRAM1_APP_ADDR, SDRAM_APP_ADDR);
/*
                //crc mram data
                crc_mram_result = crc16_emif_unaligned(mram1_base, total_len);
                sci_printf("\r\n crc_mram_result[0x%04X] \r\n", crc_mram_result);

                //cpoy data
                copy_unaligned_data(mram1_base, sdram_base, total_len);
                //memcpy((void *)sdram_base, (void *)mram1_base, MEM_DATA_LEN);
                for(i=0;i<0x100000;i++);

                //crc sdram data
                crc_sdram_result = crc16_emif_unaligned(sdram_base, total_len);
                sci_printf("\r\n crc_sdram_result[0x%04X] \r\n", crc_sdram_result);

                if(crc_mram_result == crc_sdram_result)
                {
                    for(i=0;i<0x100000;i++);
                    jump_load_app(SDRAM_APP_ADDR);
                }
                else
                {
                    sci_printf("\r\n CRC ERROR crc_mram_result[0x%04X] crc_sdram_result[0x%04X]\r\n");
                }
*/
                //cpoy data
                copy_unaligned_data(mram1_base, sdram_base, total_len);
                for(i=0;i<0x100000;i++);

                if(check_data(mram1_base, sdram_base, total_len))//娑撳秹娓剁憰锟� 鐠侊紕鐣� CRC閿涘瞼娲块幒銉︽殶閹诡喖顕В锟�
                {
                    jump_load_app(SDRAM_APP_ADDR);
                }
                else
                {
                    sci_printf("\r\n CRC ERROR [Flash]->[Sdram]\r\n");
                }
            }

            else if(0x3 == addr_32)
            {
                sci_printf("\r\n--------- Jump to SDarm [0x%08X] run app ---------\r\n", SDRAM_APP_ADDR);
                jump_load_app(SDRAM_APP_ADDR);
            }
            break;
        case 'B':
            total_len = 0;

            sscanf(buffer,"%c 0x%x %d %d", &oper, &addr_32, &chn, &total_len);
            if(0x1 == addr_32)
            {
                sci_printf("\r\n--------- Download File to Mram  [0x%08X]---------\r\n", MRAM1_APP_ADDR);
                download2update(MRAM1_APP_ADDR, chn, total_len);
            }
            else if(0x2 == addr_32)
            {
                sci_printf("\r\n--------- Download File to SDram  [0x%08X] ---------\r\n", SDRAM_APP_ADDR);
                download2update(SDRAM_APP_ADDR, chn, total_len);
            }
            else if(0x3 == addr_32)
            {
                sci_printf("\r\n--------- Download File to ram  [0x%08X] ---------\r\n", RAM_APP_ADDR);
                download2update(RAM_APP_ADDR, chn, total_len);
            }
            break;

        case 'F':

            sscanf(buffer,"%c %c %d %d %d", &oper, &uart_rw, &chn, &chn_w, &qv_flag);
            sci_printf("\r\n chn == [r]%d [w]%d flag[%d  0:Fpga_Qv  1:UART]\r\n", chn, chn_w, qv_flag);

            fpga_uart_test(uart_rw, chn, chn_w, qv_flag);
            break;
        case 'T':
            g_status = 1;
            break;
        default:
            sci_printf("Please Input Else \r\n");

            init_1553B();
            tctm_data_init();
            thread_1();

            break;
    }

    return 0;
}

void run_test( void )
{
    char rx_buffer[32] = {0,};
    char rx_data;
    uint8_t i = 0;

//    rtiDelay_ms(1000);

#if 0
    euart_init(EUART_RS422_1, EUART_BAUD_921600, EUART_PRTY_ODD, EUART_STOP_1); // 奇校验
    euart_init(EUART_RS422_2, EUART_BAUD_115200, EUART_PRTY_ODD, EUART_STOP_1);
    euart_init(EUART_RS422_3, EUART_BAUD_115200, EUART_PRTY_ODD, EUART_STOP_1);
    euart_init(EUART_RS422_4, EUART_BAUD_115200, EUART_PRTY_ODD, EUART_STOP_1);
    euart_init(EUART_FPGA   , EUART_BAUD_230400, EUART_PRTY_EVEN, EUART_STOP_1); // EUART_BAUD_230400   偶校验
#endif

    cmd_pri();

    init_1553B();//
#if 0
    while(1)
    {
        rt_isr();
    }
#endif
    memset(rx_buffer, 0x00, 32);
    do
    {
        if(g_status)
        {
            g_status = 0;
            break;
        }
        rx_data = sciReceiveByte(UART);
        if(rx_data == '\n')
        {
            parse_string_emif(rx_buffer);

            memset(rx_buffer, 0x00, 32);
            i = 0;
        }
        else
        {
            rx_buffer[i++] = rx_data;
        }

    } while(1);
}
