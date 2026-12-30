/* Pure helpers, usable by browser and Node, no external deps. */
(function(root){
  "use strict";
  const names=["tick","faults","state","flags","id","iq","id_ref","iq_ref","theta_primary","theta_shadow"];
  const namesV2=names.concat(["session_id","decimation","sample_seq","telemetry_rejected","command_epoch","command_seq","execution","identity_flags"]);
  function parseCSV(text){
    const lines=text.trim().split(/\r?\n/);
    const header=lines.shift(),fields=header===names.join(",")?names:header===namesV2.join(",")?namesV2:null;
    if(!fields)throw Error("CSV schema mismatch");const v2=fields===namesV2;
    if(lines.length>1000000)throw Error("File exceeds offline scope limit");
    let previous=null;const rows=[];
    for(const line of lines){
      const cells=line.split(",");
      if(cells.length!==fields.length||cells.some(x=>!x.trim()))throw Error("Invalid CSV row");
      const a=cells.map(Number);
      if(a.some(x=>!Number.isFinite(x))||!a.slice(0,4).every(x=>Number.isInteger(x)&&x>=0&&x<=0xffffffff))throw Error("Invalid numeric value");
      let tick=a[0];
      if(previous!==null){const d=(a[0]-(previous>>>0))>>>0;if(!d||d>=0x80000000)throw Error("Nonmonotonic tick");tick=previous+d;}
      if(v2){
        if(!a.slice(10).every(x=>Number.isInteger(x)&&x>=0&&x<=0xffffffff)||!a[10]||!a[11]||a[16]>4||a[17]>3)throw Error("Invalid v2 metadata");
        if(rows.length&&(rows[0].session_id!==a[10]||rows[0].decimation!==a[11]))throw Error("Multiple sessions or decimations; split capture before plotting");
      }
      previous=tick;rows.push({...Object.fromEntries(fields.map((n,i)=>[n,a[i]])),tick});
    }
    if(rows.length<2)throw Error("At least two records required");
    return rows;
  }
  function uniform(rows){
    if(rows.length<2)return null;const d=rows[1].tick-rows[0].tick;
    if(rows[0].session_id!==undefined&&(d!==rows[0].decimation||rows.some((r,i)=>i&&(((r.sample_seq-rows[i-1].sample_seq)>>>0)!==1||r.telemetry_rejected!==rows[i-1].telemetry_rejected))))return null;
    return rows.every((r,i)=>!i||r.tick-rows[i-1].tick===d)?d:null;
  }
  function fft(x,fs){
    const n=2**Math.floor(Math.log2(Math.min(x.length,4096)));
    if(n<8||!Number.isFinite(fs)||fs<=0)throw Error("FFT needs uniform sampling and >=8 values");
    const mean=x.slice(0,n).reduce((a,b)=>a+b,0)/n;
    const re=new Float64Array(n),im=new Float64Array(n);let sum=0;
    for(let i=0;i<n;i++){const w=.5-.5*Math.cos(2*Math.PI*i/(n-1));re[i]=(x[i]-mean)*w;sum+=w;}
    for(let i=1,j=0;i<n;i++){let bit=n>>1;for(;j&bit;bit>>=1)j^=bit;j^=bit;if(i<j)[re[i],re[j]]=[re[j],re[i]];}
    for(let len=2;len<=n;len*=2){
      for(let i=0;i<n;i+=len)for(let j=0;j<len/2;j++){
        const th=-2*Math.PI*j/len,c=Math.cos(th),s=Math.sin(th),k=i+j,l=k+len/2;
        const r=re[l]*c-im[l]*s,m=re[l]*s+im[l]*c;
        re[l]=re[k]-r;im[l]=im[k]-m;re[k]+=r;im[k]+=m;
      }
    }
    return Array.from({length:n/2+1},(_,k)=>[k*fs/n,Math.hypot(re[k],im[k])*(k===0||k===n/2?1:2)/sum]);
  }
  root.FOCScope={parseCSV,uniform,fft};if(typeof module!=="undefined")module.exports=root.FOCScope;
})(typeof globalThis!=="undefined"?globalThis:this);
