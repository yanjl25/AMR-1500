"""ATRC v1 decoding and deterministic compact snapshots (little endian)."""
import struct
import zlib

HEADER=struct.Struct('<4sBBHQIQ')
KINDS={1:'boot',2:'event',3:'sample',4:'disconnect',5:'watchdog',6:'cpu',7:'fault',8:'environment'}


def signed32(value):return value-2**32 if value>=2**31 else value


def describe(packet):
    """Human-readable interpretation; unknown payloads remain raw evidence."""
    raw=bytes.fromhex(packet['payload_hex']);kind=packet['kind_id'];result={}
    if 4<=kind<=7:
        if len(raw)<8:return {'payload_error':'missing frozen envelope'}
        n,sample_size,environment_size,_=struct.unpack_from('<4H',raw)
        if n+sample_size+environment_size+8!=len(raw):return {'payload_error':'frozen envelope lengths differ'}
        if sample_size:
            try:result['last_sample']=describe(packets(raw[8+n:8+n+sample_size])[0])
            except (ValueError,struct.error):result['last_sample_error']='invalid nested sample'
        if environment_size:
            try:result['environment']=describe(packets(raw[8+n+sample_size:])[0])
            except (ValueError,struct.error):result['environment_error']='invalid nested environment'
        raw=raw[8:8+n]
    words=list(struct.unpack('<'+'I'*(len(raw)//4),raw)) if len(raw)%4==0 else []
    if kind==1 and len(words)>=1:
        result['reset_cause_bits']=words[0]
        result['boot_identity_quality']=words[1] if len(words)>1 else 0
    elif kind==8 and len(words)==8:
        result.update(zip(['pack_mv','pack_ma','soc_permille','temperature_mdegc','sample_age_us','valid_bits','build_id','system_healthy'],words))
        result['pack_ma']=signed32(words[1]);result['temperature_mdegc']=signed32(words[3])
    elif kind==3 and len(words)==16:
        def i64(lo,hi):
            value=lo|(hi<<32);return value-2**64 if value>=2**63 else value
        result.update(di_bits=words[0],safety_faults=words[1],validity_bits=words[2],
            left_mm_s=signed32(words[3]),right_mm_s=signed32(words[4]),
            lift_target_raw=signed32(words[5]),rotate_target_raw=signed32(words[6]),
            lift_position_um=i64(words[7],words[8]),rotate_position_udeg=i64(words[9],words[10]),
            lift_velocity_um_s=signed32(words[11]),rotate_velocity_udeg_s=signed32(words[12]),
            lift_sample_age_us=words[13],rotate_sample_age_us=words[14],fsm=words[15])
    elif kind==4 and len(words)>=38:
        names=['exit_reason','rcl_code','exit_uptime_ms','startup_blocks','permits','init_state','init_reason',
            'probe_attempts','probe_failures','udp_writes_failed','udp_reads_failed','udp_timeouts','udp_errno','udp_operation','ring_overwritten']
        result.update(zip(names,words[:15]));result['rcl_code']=signed32(words[1]);result['udp_errno']=signed32(words[12])
        result['publish_failures']=words[15:20];result['publish_consecutive']=words[20:25]
        result['publish_last_error']=[signed32(v) for v in words[25:30]]
        result.update(zip(['eth_rx','eth_tx','eth_tx_timeout','eth_dma_errors','eth_rx_alloc_fail','eth_rx_pbuf_fail','eth_read_not_ready_or_error','eth_rx_buffer_unavailable'],words[30:38]))
    elif kind==5 and len(words)==16:
        result.update(check_now_us=words[0],late_mask=words[1],never_started_mask=words[2],unhealthy_count=words[3],
            last_alive_us_by_slot=words[4:14],diag_phase=words[14],diag_phase_at_us=words[15])
    elif kind==5 and len(words)>=14 and (len(words)-14)%5==0:
        result.update(check_now_us=words[0],late_mask=words[1],never_started_mask=words[2],unhealthy_count=words[3])
        count=(len(words)-14)//5
        result['slots']=[dict(zip(['last_alive_us','reports','late_count','deadline_us','ever_alive'],words[4+i*5:9+i*5])) for i in range(count)]
        result['diagnostic']=dict(zip(['phase','phase_at_us','begin_us','end_us','last_duration_us','max_duration_us','max_start_interval_us','cycles','running','seen'],words[4+count*5:]))
    elif kind==6 and len(words)==5:
        result.update(zip(['cfsr','hfsr','mmfar','bfar','ipsr'],words))
        result['timestamp_basis']='last completed trace timestamp; fault-time clock not read'
    elif kind in (2,7) and len(words)>=3:
        if words[0]==0x0304 and len(words)>=4:
            result.update(event='state_publish_failed',topic_reason=words[1],rcl_code=signed32(words[2]),
                uptime_ms=words[3],rcl_text=raw[16:].split(b'\0')[0].decode('utf-8',errors='replace'))
        elif words[0]==0x0f01:result.update(event='later_fault_not_retained',kind=words[1],total=words[2])
        elif len(words)>=4:result.update(event_code=words[0],level=words[1],a=words[2],b=words[3])
    if not result:result['payload_uninterpreted']=True
    return result


def packets(raw):
    raw=bytes(raw)
    if len(raw)>512:raise ValueError('Transport frame too large')
    if raw.startswith(b'ATB1'):
        if len(raw)<6:raise ValueError('Short batch')
        count=struct.unpack_from('<H',raw,4)[0];at=6;result=[]
        if not 1<=count<=5:raise ValueError('Invalid batch count')
        for _ in range(count):
            if at+2>len(raw):raise ValueError('Short batch length')
            n=struct.unpack_from('<H',raw,at)[0];at+=2
            if at+n>len(raw):raise ValueError('Short batch body')
            if raw[at:at+4]!=b'ATRC':raise ValueError('Nested/unknown batch packet')
            result.extend(packets(raw[at:at+n]));at+=n
        if at!=len(raw):raise ValueError('Trailing batch data')
        return result
    if len(raw)<32:raise ValueError('Short trace packet')
    magic,version,kind,size,boot,seq,uptime=HEADER.unpack_from(raw)
    if magic!=b'ATRC' or version!=1 or kind not in KINDS or size>384 or len(raw)!=size+32:
        raise ValueError('Unknown trace schema/length')
    if zlib.crc32(raw[:-4])!=struct.unpack_from('<I',raw,len(raw)-4)[0]:raise ValueError('Trace CRC mismatch')
    if 4<=kind<=7:
        payload=raw[28:-4]
        if len(payload)<8:raise ValueError('Short frozen envelope')
        event_size,sample_size,environment_size,reserved=struct.unpack_from('<4H',payload)
        if reserved or 8+event_size+sample_size+environment_size!=size:
            raise ValueError('Frozen envelope length/reserved mismatch')
        at=8+event_size
        for length,expected in ((sample_size,3),(environment_size,8)):
            if length:
                nested=payload[at:at+length]
                if not nested.startswith(b'ATRC') or len(nested)<6 or nested[5]!=expected:
                    raise ValueError('Invalid nested evidence kind')
                packets(nested)
            at+=length
    return [{'boot':f'{boot:016x}','sequence':seq,'uptime_us':uptime,'kind':KINDS[kind],
             'kind_id':kind,'payload_hex':raw[28:-4].hex(),'raw':raw}]


# A binary snapshot is exactly256B. Float64 fields preserve SI precision and
# continuous angle; integer diagnostic words retain their 32-bit bit patterns.
FLOATS=[('/mechanism_state','lift_velocity'),('/mechanism_state','rotate_velocity'),
        ('/mechanism_state','lift_height'),('/mechanism_state','rotate_angle'),
        ('/wheel/odom','pose.pose.position.x'),('/wheel/odom','pose.pose.position.y'),
        ('/wheel/odom','pose.pose.orientation.z'),('/wheel/odom','pose.pose.orientation.w'),
        ('/wheel/odom','twist.twist.linear.x'),('/wheel/odom','twist.twist.angular.z')]
WORDS=[('/system_status','uptime_ms'),('/system_status','fsm'),('/system_status','reset_cause_bits'),
       ('/firmware_diagnostics','build_id'),('/firmware_diagnostics','startup_blocks'),
       ('/firmware_diagnostics','startup_permits'),('/mechanism_state','init_state'),
       ('/mechanism_state','init_reason'),('/mechanism_state','lift_sample_age_ms'),
       ('/mechanism_state','rotate_sample_age_ms')]
FLAGS=[('/mechanism_state',k) for k in ['motion_allowed','lift_velocity_valid','rotate_velocity_valid',
       'lift_position_valid','rotate_position_valid','lift_referenced','rotate_referenced',
       'lift_upper_active','lift_lower_active','rotate_zero_active','lift_upper_valid','lift_lower_valid','rotate_zero_valid']]
FLAGS += [('/system_status','agent_online'),('/system_status','fsm_valid'),('/battery_state','charging')]
FLAGS += [('/battery_state',k) for k in ['data_valid','bms_online','temperature_valid']]
SNAPSHOT=struct.Struct('<QQ10d40I')
assert SNAPSHOT.size==256


def field(data,path,default=0):
    for key in path.split('.'):
        if not isinstance(data,dict) or key not in data:return default
        data=data[key]
    return data


def snapshot(latest,mono_ns):
    flags=sum(int(bool(field(latest.get(t,{}),k)))<<i for i,(t,k) in enumerate(FLAGS))
    valid=sum(int(t in latest)<<i for i,t in enumerate(sorted(set(t for t,_ in FLOATS+WORDS)|{'/battery_state'})))
    floats=[float(field(latest.get(t,{}),k)) for t,k in FLOATS]
    words=[int(field(latest.get(t,{}),k))&0xffffffff for t,k in WORDS]
    diag=latest.get('/firmware_diagnostics',{})
    for key in ['motor_target_raw','motor_velocity_raw','motor_feedback_age_ms','motor_status_word']:
        array=diag.get(key,[]);words.extend((int(array[i]) if i<len(array) else 0)&0xffffffff for i in range(4))
    words.extend(int(diag.get(k,0))&0xffffffff for k in ['motor_status_valid_bits','motor_feedback_valid_bits','motor_target_valid_bits','can_busoff_count'])
    battery=latest.get('/battery_state',{})
    words.extend(int(battery.get(k,0))&0xffffffff for k in ['pack_mv','pack_ma','soc_permille','temperature_mdegc','sample_age_ms'])
    # Include source receive ages so held/repeated samples never claim fresh50Hz.
    for topic in ['/mechanism_state','/wheel/odom','/system_status','/firmware_diagnostics','/battery_state']:
        stamp=latest.get('_received',{}).get(topic)
        words.append(min(0xffffffff,(mono_ns-stamp)//1000000) if stamp is not None else 0xffffffff)
    assert len(words)==40
    return SNAPSHOT.pack(flags,valid,*floats,*words)


def dictionary():
    return {'schema':'amr-rk-snapshot-1','size':256,'format':SNAPSHOT.format,
            'source_valid_bits':sorted(set(t for t,_ in FLOATS+WORDS)|{'/battery_state'}),
            'flags':FLAGS,'float64':FLOATS,'uint32_prefix':WORDS,
            'arrays':['motor_target_raw[4]','motor_velocity_raw[4]','motor_feedback_age_ms[4]','motor_status_word[4]'],
            'health':['motor_status_valid_bits','motor_feedback_valid_bits','motor_target_valid_bits','can_busoff_count'],
            'battery':['pack_mv','pack_ma','soc_permille','temperature_mdegc','sample_age_ms'],
            'receive_age_ms':['mechanism_state','wheel/odom','system_status','firmware_diagnostics','battery_state']}


def decode_snapshot(raw):
    import math
    flags,sources,*values=SNAPSHOT.unpack(bytes(raw));floats=values[:10];words=values[10:]
    result={'flags':{t+'.'+k:bool(flags&(1<<i)) for i,(t,k) in enumerate(FLAGS)},
            'source_seen':{t:bool(sources&(1<<i)) for i,t in enumerate(dictionary()['source_valid_bits'])},'values':{}}
    for (topic,key),value in zip(FLOATS,floats):
        result['values'][topic+'.'+key]=value if math.isfinite(value) else {'nonfinite_ieee754_le':struct.pack('<d',value).hex()}
    result['values'].update({t+'.'+k:v for (t,k),v in zip(WORDS,words[:10])})
    at=10
    for name in ['motor_target_raw','motor_velocity_raw','motor_feedback_age_ms','motor_status_word']:
        array=words[at:at+4];at+=4
        result[name]=[signed32(x) for x in array] if name in ('motor_target_raw','motor_velocity_raw') else array
    result.update(zip(dictionary()['health'],words[26:30]))
    result['battery']=dict(zip(dictionary()['battery'],words[30:35]))
    for name in ['pack_ma','temperature_mdegc']:result['battery'][name]=signed32(result['battery'][name])
    result['receive_age_ms']=dict(zip(dictionary()['receive_age_ms'],words[35:40]))
    return result
