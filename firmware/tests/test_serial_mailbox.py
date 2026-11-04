"""编译真实串口函数：长度边界与中断抢占注入，不打开硬件。"""
from pathlib import Path
import subprocess
import tempfile
from source_for_tests import c_function

ROOT=Path(__file__).resolve().parents[2]
source=(ROOT/'firmware/system/Serial.c').read_text(encoding='utf8')
harness=r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#define SERIAL_PAYLOAD_SIZE 15
#define SERIAL_MSG_DYNAMIC 'D'
#define USART1 0
#define USART_IT_RXNE 1
#define SET 1
static uint8_t Serial_RxPacket[15],Serial_RxType,Serial_RxFlag;
static uint8_t ordinary_payload[15],ordinary_type,dynamic_payload[15],dynamic_pending;
static uint8_t RxState,input;
static unsigned mask,inject_after_unlock,count;
static char output[2048];
void USART1_IRQHandler(void);
uint8_t Serial_GetRxMessage(uint8_t);
static unsigned __get_PRIMASK(void){return mask;}
static void __disable_irq(void){mask=1;}
static void publish(uint8_t type,uint8_t value){
 uint8_t frame[19]={255,type};uint8_t sum=type;
 for(unsigned i=0;i<15;i++){frame[i+2]=value;sum^=value;}
 frame[17]=sum;frame[18]=254;
 for(unsigned i=0;i<19;i++){input=frame[i];USART1_IRQHandler();}
}
static void __set_PRIMASK(unsigned saved){mask=saved;if(!saved && inject_after_unlock){inject_after_unlock=0;publish('P','B');}}
static unsigned USART_GetITStatus(int p,int it){(void)p;(void)it;return 1;}
static uint8_t USART_ReceiveData(int p){(void)p;return input;}
static void USART_ClearITPendingBit(int p,int it){(void)p;(void)it;}
static void Serial_SendByte(uint8_t b){assert(count<sizeof output);output[count++]=(char)b;}
'''
names=['Serial_SendString','Serial_TakeMessage','Serial_GetRxFlag','Serial_GetRxMessage','Serial_ClearRxPacket','Serial_TakeDynamic','USART1_IRQHandler']
tests=r'''
int main(void){
 char text[1025];memset(text,'L',sizeof text);
 unsigned lengths[]={0,1,254,255,256,319,1024};
 for(unsigned i=0;i<sizeof lengths/sizeof lengths[0];i++){
  unsigned n=lengths[i];text[n]=0;count=0;Serial_SendString(text);assert(count==n);text[n]='L';
 }
 publish('P','A');inject_after_unlock=1;assert(Serial_GetRxMessage('P'));
 for(unsigned i=0;i<15;i++)assert(Serial_RxPacket[i]=='A');
 assert(Serial_RxFlag); /* B已到，但不能修改前台正在解析的A。 */
 assert(!Serial_GetRxMessage('Q'));assert(Serial_RxPacket[0]=='A');
 assert(Serial_GetRxMessage('P'));assert(Serial_RxPacket[0]=='B');assert(!Serial_RxFlag);
 publish('Q','C');mask=1;assert(Serial_GetRxMessage('Q'));assert(mask==1);mask=0;
 publish('D','Z');assert(!Serial_RxFlag);uint8_t packet[15];assert(Serial_TakeDynamic(packet));assert(packet[0]=='Z');
 publish('E','X');assert(Serial_GetRxFlag());assert(Serial_RxType=='E');
 Serial_ClearRxPacket();assert(!Serial_RxType && !Serial_RxPacket[0]);
 puts("serial: long logs, IRQ handoff, mismatch retention, mask restoration and independent dynamic mailbox passed");
}
'''
with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
    c=Path(folder)/'serial.c';exe=Path(folder)/'serial.exe'
    c.write_text(harness+'\n'.join(c_function(source,n)for n in names)+tests,encoding='utf8')
    subprocess.run(['gcc','-std=c99','-O2','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True,timeout=5)
