#include "YX6300.h"

YX6300::YX6300(HardwareSerial &serial, uint32_t buad=9600):
    _serial(serial), _buad(9600) {}


bool YX6300::init(){
    _serial.begin(9600);
    if(!_serial){
      return false;
    }
    delay(500);
    sendCmd(SELECT_DEVICE,0x02);
    delay(250);
    return true;
};

void YX6300::sendCmd(int8_t command, int16_t data){
    delay(20);
    _send_buf[0] = 0x7e;
    _send_buf[1] = 0xff;
    _send_buf[2] = 0x06;
    _send_buf[3] = command;
    _send_buf[4] = 0x01;
    _send_buf[5] = (int8_t)(data >> 8);
    _send_buf[6] = int8_t(data);
    _send_buf[7] = 0xef;

    for (uint8_t i = 0; i < 8; i++){
        _serial.write(_send_buf[i]);
    }
    
      _mp3Answer = decodeMP3Answer();
    
}
String YX6300::sanswer(void){
    uint8_t i =0;
    String mp3answer = "";
    while (_serial.available() && (i < 10))
    {
        uint8_t b = _serial.read();
        _ansbuf[i] = b;
        i++;
        mp3answer += sbyte2hex(b);
    }
    if (i == 0) return "???: no data";  // nothing was read
    if ((_ansbuf[0] == 0x7E) && (_ansbuf[9] == 0xEF)){
        return mp3answer;
    }

    return "???: "+ mp3answer;
}

String YX6300::sbyte2hex(uint8_t b){
    String shex;
    shex = "0x";
    if (b<10) shex += "0";
    shex += String(b,HEX);
    shex += " ";
    return shex;
}

String YX6300::decodeMP3Answer(){
    String decodedMP3Answer = "";

    decodedMP3Answer += sanswer();
    switch (_ansbuf[3]) {
    case 0x3A:
      decodedMP3Answer += " -> Memory card inserted.";
      break;

    case 0x3D:
      decodedMP3Answer += " -> Completed play num " + String(_ansbuf[6], DEC);
      break;

    case 0x40:
      decodedMP3Answer += " -> Error";
      break;

    case 0x41:
      decodedMP3Answer += " -> Data recived correctly. ";
      break;

    case 0x42:
      decodedMP3Answer += " -> Status playing: " + String(_ansbuf[6], DEC);
      break;

    case 0x48:
      decodedMP3Answer += " -> File count: " + String(_ansbuf[6], DEC);
      break;

    case 0x4C:
      decodedMP3Answer += " -> Playing: " + String(_ansbuf[6], DEC);
      break;

    case 0x4E:
      decodedMP3Answer += " -> Folder file count: " + String(_ansbuf[6], DEC);
      break;

    case 0x4F:
      decodedMP3Answer += " -> Folder count: " + String(_ansbuf[6], DEC);
      break;
  }
//   _mp3Answer = decodedMP3Answer;
  return decodedMP3Answer;
}

void YX6300::showMP3(Stream& serial_debug){
    // String msg = _mp3Answer;
    serial_debug.println(_mp3Answer);
}

void YX6300::sendState(RobotState state){
  uint8_t _state = (uint8_t)state;
  if(_state == _last_state){
    return;
  }
  _last_state = _state;

  switch (_last_state)
  {
  case RobotState::MOVING:
    sendCmd(SINGLE_CYCLE_PLAY,RobotState::MOVING);
    /* code */
    break;
  
  case RobotState::REACHED:
    sendCmd(SINGLE_CYCLE_PLAY,RobotState::REACHED);
    /* code */
    break;
  case RobotState::HELPME:
    sendCmd(SINGLE_CYCLE_PLAY,RobotState::HELPME);
    /* code */
    break;
  case RobotState::OBS:
    sendCmd(SINGLE_CYCLE_PLAY,RobotState::OBS);
    /* code */
    break;

  case RobotState::FLEETLOST:
    sendCmd(SINGLE_CYCLE_PLAY,RobotState::FLEETLOST);
    /* code */
    break;
  
  default:
    sendCmd(STOP_PLAY,0);
    break;
  }
}