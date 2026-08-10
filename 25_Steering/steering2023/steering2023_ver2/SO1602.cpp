/*SO1602(LCD)用のクラス定義とか色々*/

#include "property.h"
#include "pitch.h"


//パブリック!!!!

void SO1602Class :: setup(uint8_t slave_address) {
  addr = slave_address;
  
  delay(100);
  write_command(CLEAR_DISPLAY);
  delay(20);
  write_command(RETURN_HOME);
  delay(2);
  write_command(DISPLAY_ON);
  delay(2);
  write_command(CLEAR_DISPLAY);
  delay(20);
}


void SO1602Class :: output(String line_1, String line_2){
  write_command(RETURN_HOME); //なぜかこのコマンドが機能しない. なぜ???

  for(int i=0; i<40; i++){ //なぜかDDRAMへ入力するバッファを40個埋めないと次の行に行かない. なぜ???
    write_data(line_1[i]);
  }

//  write_command(0b10000000 || 0x20); //ここがわからないポイント. なぜDDRAMの指定が機能しない?
  
  for(int i=0; i<40; i++){
    write_data(line_2[i]);
  }
 
  set_contrast(0xFF);
}


//プライベート!!!!

void SO1602Class :: write_command(uint8_t t_command){
  Wire.beginTransmission(addr);
  Wire.write(RS_CMD);
  Wire.write(t_command);
  Wire.endTransmission();
  delay(10);
}


void SO1602Class :: write_data(uint8_t t_data){
  Wire.beginTransmission(addr);
  Wire.write(RS_DATA);
  Wire.write(t_data);
  Wire.endTransmission();
  delay(1);
}


void SO1602Class :: set_contrast(uint8_t bright_level){
  write_command(RE_HIGH);         //RE=1 0x2A 
  write_command(SD_HIGH);         //SD=1 0x79
  write_command(SET_CONTRAST);    //contrast set command 0x81
  write_command(bright_level);    //contrast value
  write_command(SD_LOW);          //SD=0 0x78
  write_command(EXTEND_DEFAULT);  //0x08
  delay(100);
}
