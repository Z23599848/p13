"use strict";
const concat = (...pieces) => Buffer.concat(pieces);
function ulog({altitude=42.125, fix=3, valid=1, speed=2, stamp=1000000n, count=2}={}) {
  const frame=(type,data)=>{
    const header=Buffer.alloc(3);
    header.writeUInt16LE(data.length);
    header[2]=type.charCodeAt(0);
    return concat(header,data);
  };
  const topic="vehicle_gps_position";
  const fields="uint64_t timestamp;double altitude_msl_m;float vel_m_s;uint8_t fix_type;bool vel_ned_valid;";
  const bytes=[Buffer.from([85,76,111,103,1,18,53,1]),Buffer.alloc(8),
    frame("F",Buffer.from(topic+":"+fields)),frame("A",concat(Buffer.from([0,33,0]),Buffer.from(topic)))];
  for (let i=0;i<count;i++) {
    const row=Buffer.alloc(24);
    row.writeUInt16LE(33);
    row.writeBigUInt64LE(stamp+BigInt(i)*250000n,2);
    row.writeDoubleLE(altitude+i,10);
    row.writeFloatLE(speed+i,18);
    row[22]=fix; row[23]=valid;
    bytes.push(frame("D",row));
  }
  return Buffer.concat(bytes);
}

function dataflash({instance=0, count=2}={}) {
  const fmt=Buffer.alloc(89);
  fmt.set([163,149,128,130,21]);
  fmt.write("GPS",5); fmt.write("QBBef",9); fmt.write("TimeUS,I,Status,Alt,Spd",25);
  const bytes=[fmt];
  for (let i=0;i<count;i++) {
    const msg=Buffer.alloc(21);
    msg.set([163,149,130]);
    msg.writeBigUInt64LE(93000000n+BigInt(i)*500000n,3);
    msg[11]=instance; msg[12]=3;
    msg.writeInt32LE(4450+i*10,13); msg.writeFloatLE(3-i,17);
    bytes.push(msg);
  }
  return Buffer.concat(bytes);
}
module.exports={ulog,dataflash};
