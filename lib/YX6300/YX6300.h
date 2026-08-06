#ifndef YX6300_H
#define YX6300_H

#include <Arduino.h>
#include "Reg.h"

enum cmd
{
    NEXT_SONG = 0x01,
    PREVIOS_SONG = 0x02,
    PLAY_WITH_INDX = 0x03,
    VOL_UP = 0x04,
    VOL_DOW = 0x05,
    SET_VOL = 0x06,
    SINGLE_CYCLE_PLAY = 0x08,
    SELECT_DEVICE = 0x09,
    SLEEP_MODE = 0X0A,
    WAKE_UP = 0x0B,
    RESET = 0x0C,
    PLAY = 0x0D,
    PUASE = 0x0E,
    PLAY_WITH_DIR_FILE_NAME = 0x0F,
    STOP_PLAY = 0X16,
    CYCLE_PLAY_WITH_DIR_NAME = 0x17,
    SET_SINGLE_CYCLE_PLAY = 0x19,
    SET_DAC = 0x1A,
    PLAY_WITH_VOL = 0x22,
    PLAYING_N = 0x4C,
    QUERY_STATUS = 0x42,
    QUERY_VOLUME = 0x43,
    QUERY_FLDR_TRACKS = 0x4e,
    QUERY_TOT_TRACKS = 0x48,
    QUERY_FLDR_COUNT = 0x4f
};

enum RobotState{
    MOVING = 1,
    REACHED = 2,
    HELPME = 3,
    OBS = 4,
    FLEETLOST = 5
};

class YX6300{
    private:
        int8_t _send_buf[8]={0};
        uint8_t _ansbuf[10]={0};
        String _mp3Answer;
        HardwareSerial &_serial;
        uint32_t _buad;
        uint8_t _last_state;
          
    public:
        YX6300(HardwareSerial &serial, uint32_t buad);
        
        bool init();
        void sendCmd(int8_t command, int16_t data);
        String sanswer(void);
        String sbyte2hex(uint8_t b);
        String decodeMP3Answer();
        void showMP3(Stream& serial_debug);
        void sendState(RobotState state);

};

#endif
