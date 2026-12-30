const assert=require('node:assert/strict');
const s=require('../tools/studio/scope.js');
let rows=s.parseCSV('tick,faults,state,flags,id,iq,id_ref,iq_ref,theta_primary,theta_shadow\n4294967292,0,2,7,0,1,0,1,0,0\n0,0,2,7,0,2,0,1,0,0');
assert.equal(rows[1].tick,4294967296);assert.equal(s.uniform(rows),4);
assert.throws(()=>s.parseCSV('tick,d\n0,1'));
const fs=1024,n=1024,f=64,x=Array.from({length:n},(_,i)=>2*Math.sin(2*Math.PI*f*i/fs));
const fft=s.fft(x,fs);
const peak=fft.reduce((a,b)=>a[1]>b[1]?a:b);
assert.equal(peak[0],64);assert.ok(Math.abs(peak[1]-2)<.01);
console.log('scope CSV wrap and known FFT amplitude PASS');

const h2="tick,faults,state,flags,id,iq,id_ref,iq_ref,theta_primary,theta_shadow,session_id,decimation,sample_seq,telemetry_rejected,command_epoch,command_seq,execution,identity_flags";
let v2=s.parseCSV(h2+"\n0,0,2,7,0,1,0,1,0,0,123,4,4294967295,0,5,2,2,3\n4,0,2,7,0,1,0,1,0,0,123,4,0,0,5,3,2,3");
assert.equal(s.uniform(v2),4);
v2[1].sample_seq=1;assert.equal(s.uniform(v2),null);
v2[1].sample_seq=0;v2[1].telemetry_rejected=1;assert.equal(s.uniform(v2),null);
assert.throws(()=>s.parseCSV(h2+"\n0,0,2,7,0,1,0,1,0,0,123,4,0,0,5,2,2,3\n4,0,2,7,0,1,0,1,0,0,124,4,1,0,5,3,2,3"));
console.log("scope v2 source identity & FFT gap rejection PASS");
