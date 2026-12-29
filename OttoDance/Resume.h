#pragma once
#include <EEPROM.h>
#ifdef __AVR__
#include <avr/wdt.h>
// Считываем причину сброса до запуска библиотек. Загрузчик работает ещё раньше.
// Если он очистил MCUSR, пробуем определить тёплый старт по метке в ОЗУ.
volatile uint8_t bootFlags __attribute__((section(".noinit")));
volatile uint32_t warmMark __attribute__((section(".noinit")));
void captureBoot() __attribute__((naked,used,section(".init3")));
void captureBoot(){
  bootFlags=MCUSR;
  MCUSR=0;
  wdt_disable();
  // Секция .init3 переходит к следующей части запуска без команды ret.
}
#endif

namespace Resume {
  // EEPROM 0–3 заняты калибровкой Otto. Под очередь выделены байты 32–159.
  // Распределяем записи по 32 ячейкам журнала, по 4 байта на каждую.
  const byte slots=32, tag=0xA7;
  byte lastSlot=slots-1, sequence=255, saved=255;

  // При сбое в момент записи предыдущая ячейка остаётся целой.
  // Последним записываем признак готовности. Контрольный байт помогает
  // отличить повреждённые записи от корректных. Ноты в EEPROM не пишутся.
  void save(byte index){
    if(index==saved)return;
    lastSlot=(lastSlot+1)%slots;
    ++sequence;
    int a=32+4*lastSlot;
    EEPROM.update(a,0);
    EEPROM.update(a+1,sequence);
    EEPROM.update(a+2,index);
    EEPROM.update(a+3,byte(sequence^index^0x5C));
    EEPROM.update(a,tag);
    saved=index;
  }

  bool resetRequested(){
    const uint32_t mark=0x4F745431UL;
    bool warm=(warmMark==mark);
    warmMark=mark;
    // PORF и BORF означают включение или просадку питания.
    // EXTRF — внешний сброс, включая Reset и автосброс через USB.
    if(bootFlags & 5)return false;
    if(bootFlags & 2)return true;
    // Если причина неизвестна, после полного отключения метка обычно исчезает.
    // Короткое отключение может сохранить ОЗУ и выглядеть как Reset.
    return bootFlags==0 && warm;
  }

  byte begin(byte count){
    bool restart=resetRequested();
    lastSlot=slots-1;sequence=saved=255;
    for(byte i=0;i<slots;i++){
      int a=32+4*i;
      if(EEPROM.read(a)!=tag)continue;
      byte n=EEPROM.read(a+1), index=EEPROM.read(a+2);
      if(index>=count || EEPROM.read(a+3)!=byte(n^index^0x5C))continue;
      // Вычитание по модулю 256 учитывает переход счётчика с 255 на 0.
      if(saved==255 || byte(n-sequence)<128){
        lastSlot=i;sequence=n;saved=index;
      }
    }
    if(restart || saved==255)save(0);
    return saved;
  }
}
