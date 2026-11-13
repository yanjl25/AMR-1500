"""Analyze verified original Flash images. Never opens a debug probe or writes Flash."""

# Resolve both the grouped repository layout and flat exported tool bundles.
from pathlib import Path as _AMR_ToolPath
import sys as _AMR_tool_sys
_AMR_TOOLS_DIR = _AMR_ToolPath(__file__).resolve().parent
if (_AMR_TOOLS_DIR.parent / '_tool_entry.py').is_file():
    _AMR_TOOLS_DIR = _AMR_TOOLS_DIR.parent
if str(_AMR_TOOLS_DIR) not in _AMR_tool_sys.path:
    _AMR_tool_sys.path.insert(0, str(_AMR_TOOLS_DIR))

import argparse,hashlib,json,struct
from pathlib import Path

SIZE=16*1024*1024
ASSETS=[('GBK_HZ1616.FON',10,64),('GBK_HZ2424.FON',75,144),('UNIGBK.BIN',332,43),
        ('stxihei16.xbf',380,348),('kaiti24.xbf',750,628)]
REGIONS=[('原厂基本读写测试区',0,4096),('裸机触摸校准约定区',4096,8192),
 ('STemWin触摸校准约定区',8192,12288),('低地址其他保留',12288,40960),
 ('16×16点阵字库保留区',40960,303104),('字库间保留',303104,307200),
 ('24×24点阵字库保留区',307200,897024),('字库间保留',897024,1359872),
 ('Unicode/GBK转换表保留区',1359872,1536000),('字库间保留',1536000,1556480),
 ('STemWin字库及预留区',1556480,7340032),('原厂FatFS逻辑盘约定区',7340032,SIZE)]


def analyze(folder,asset_dir):
    manifest=json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
    if manifest['status']!='two_full_reads_bytewise_and_SHA256_verified':raise ValueError('Backup not complete/verified')
    first=(folder/manifest['passes'][0]['file']).read_bytes();second=(folder/manifest['passes'][1]['file']).read_bytes()
    if len(first)!=SIZE or first!=second:raise ValueError('Full image size/content mismatch')
    digest=hashlib.sha256(first).hexdigest()
    if any(p['sha256']!=digest for p in manifest['passes']):raise ValueError('Recorded hash differs')
    result=dict(status='verified_image_analyzed_no_partition_changed',bytes=SIZE,sha256=digest,assets=[],regions=[],
      limitations=['JEDEC capacity code does not independently prove physical address uniqueness',
       'all-FF bytes do not prove ownership or authorize erase',
       'legacy region boundaries are example-code conventions, not a partition table stored on the chip'])
    for name,sector,count in ASSETS:
        reference=(asset_dir/name).read_bytes();start=sector*4096;end=start+len(reference);actual=first[start:end]
        result['assets'].append(dict(file=name,start=start,end_exclusive=end,bytes=len(reference),
          reserved_end_exclusive=(sector+count)*4096,bytewise_matches_vendor=actual==reference,
          expected_sha256=hashlib.sha256(reference).hexdigest(),actual_sha256=hashlib.sha256(actual).hexdigest()))
    for name,start,end in REGIONS:
        block=first[start:end]
        result['regions'].append(dict(name=name,start=start,end_exclusive=end,bytes=end-start,
            non_ff_bytes=len(block)-block.count(255),all_ff=all(v==255 for v in block),
            sha256=hashlib.sha256(block).hexdigest()))
    result['sectors']=[dict(address=i,non_ff_bytes=4096-first[i:i+4096].count(255)) for i in range(0,SIZE,4096)]
    calibration=struct.unpack('<28i',first[4096:4208])
    result['touch_calibration']=dict(address=4096,bytes=112,flag=hex(calibration[0]),
        lcd_x=list(calibration[1:6]),lcd_y=list(calibration[6:11]),touch_x=list(calibration[11:16]),
        touch_y=list(calibration[16:21]),adjust=list(calibration[21:28]),
        interpretation='Matches vendor 4-byte-aligned 28-int XPT2046 structure and AA55 flag; writer/build provenance not proven')
    fat=first[0x700000:]
    result['legacy_fatfs']=dict(start=0x700000,end_exclusive=SIZE,sector_bytes=4096,sectors=2304,
        all_ff=all(v==255 for v in fat),signature_55aa_at_first_512_sector=fat[510:512]==bytes.fromhex('55aa'),
        interpretation='Vendor example reservation, not necessarily the actual on-board disk base')
    result['mbr_candidates']=[]
    for address in range(0,SIZE,4096):
        block=first[address:address+512]
        if block[510:512]!=bytes.fromhex('55aa'):continue
        entries=[]
        for i in range(4):
            entry=block[446+i*16:462+i*16];lba,count=struct.unpack_from('<II',entry,8)
            if not any(entry):continue
            candidates=[]
            for sector_size in [512,4096]:
                offset=address+lba*sector_size
                if offset+512<=SIZE:
                    boot=first[offset:offset+512]
                    candidates.append(dict(assumed_sector_size=sector_size,boot_address=offset,
                        boot_all_ff=boot==bytes([255])*512,boot_has_55aa=boot[510:512]==bytes.fromhex('55aa')))
            entries.append(dict(number=i+1,type_code=hex(entry[4]),first_lba=lba,sectors=count,boot_candidates=candidates))
        if entries:result['mbr_candidates'].append(dict(address=address,entries=entries,
            interpretation='MBR-shaped record; type01 means FAT12. No mount/repair; historical sector-size provenance not assumed'))
    result['ota_candidate_range_all_ff']=first[0x700000:0x900000]==bytes([255])*0x200000
    return result


def render(result):
    rows=['# 外部Flash完整备份与分区分析','',
      '两次独立全片读取逐字节一致，每份16,777,216字节。备份过程中未复位、烧录或擦写Flash；临时借用DMA2与4KiB备份SRAM，原始SRAM内容已保存并逐字节恢复。',
      '',f"SHA-256：`{result['sha256']}`",'',
      '原始文件：[首次读取](pass-1.bin)、[独立复读](pass-2.bin)、[备份过程清单](manifest.json)。两份都保留，不覆盖。','',
      '| 原厂资源 | 地址范围（含首尾） | 实际非FF字节 | 全区FF |', '|---|---|---:|---|']
    for r in result['regions']:rows.append(f"|{r['name']}|0x{r['start']:06X}～0x{r['end_exclusive']-1:06X}|{r['non_ff_bytes']}|{'是' if r['all_ff'] else '否'}|")
    rows+=['','这些边界来自原厂例程约定，不是芯片内的分区表。空白区域仍可能承担原厂保留用途，未作任何格式化或分区变更。','',
      '| 已识别文件 | 起始地址 | 文件字节数 | 与原厂文件逐字节一致 |','|---|---|---:|---|']
    for a in result['assets']:rows.append(f"|{a['file']}|0x{a['start']:06X}|{a['bytes']}|{'是' if a['bytewise_matches_vendor'] else '否'}|")
    rows+=['','0x001000处包含0xAA55标志及112字节结构，与原厂XPT2046触摸校准格式匹配，保留原值。首个4KiB区域的具体最后写入程序未知，不能仅凭原厂测试区约定认定来源。',
      '', '原厂FatFS盘从0x700000开始，4096字节/扇区、2304扇区，共9MiB；手册概述“8MB”与例程不一致，以地址宏和实测分别记录。',
      '原厂表格称触摸参数64字节，但所提供结构是28个32位整数、共112字节；某触摸例程把地址定义为0，而本板有效结构在0x1000，必须保留版本差异，不能照抄地址。',
      '', '## 实板文件系统遗留','']
    for m in result['mbr_candidates']:
        rows.append(f"0x{m['address']:06X}含MBR形态记录和55AA签名，分区条目：")
        rows.append('')
        for entry in m['entries']:
            rows.append(f"- 类型{entry['type_code']}，起始LBA={entry['first_lba']}，扇区数={entry['sectors']}。")
            for boot in entry['boot_candidates']:
                rows.append(f"  按{boot['assumed_sector_size']}字节/扇区试算的引导区0x{boot['boot_address']:06X}：全FF={boot['boot_all_ff']}，55AA={boot['boot_has_55aa']}。")
    rows+=['','实板MBR位置不同于119号例程磁盘起点，来源/版本待确认；不能认定为可用文件系统，也不能当作无主空白区。没有执行挂载、修复、格式化或删除。',
      '', '## OTA用途建议（尚未采用）','',
      '保留0x000000～0x6FFFFF全部原厂资源，并保留0x900000～0xFFFFFF的MBR及文件系统遗留。若明确本AMR弃用119号例程从0x700000开始的FatFS约定，可评审重用0x700000～0x8FFFFF两个当前空白槽。候选如下，仅用于评审，不构成擦写授权：','',
      '| 候选范围 | 用途 |','|---|---|',
      '|0x700000～0x7FFFFF|候选新镜像槽；首4KiB为该槽元信息，其余1020KiB存镜像|',
      '|0x800000～0x8FFFFF|候选旧镜像回退槽；同样预留4KiB头部|',
      '|0x900000～0xFFFFFF|保留文件系统遗留，不写入|','',
      '各槽1020KiB可用镜像空间不代表内部Flash分区已确认为1MiB；内部容量和引导区仍单独核定。升级状态原子提交、掉电恢复和元数据冗余另行设计。本轮未执行擦写、掉电中断、引导安装或OTA恢复验证。后续擦写测试须先确认弃用/迁移原厂FatFS，选定独立测试扇区，再保存测试前原始内容。',
      '', '底层证据：[分区与逐扇区统计](partition-analysis.json)。']
    return '\n'.join(rows)+'\n'


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--backup-dir',type=Path,required=True);p.add_argument('--assets',type=Path,required=True);a=p.parse_args()
    r=analyze(a.backup_dir,a.assets)
    (a.backup_dir/'partition-analysis.json').write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    (a.backup_dir/'备份与分区分析.md').write_text(render(r),encoding='utf-8')
    print(json.dumps({k:v for k,v in r.items() if k not in ['sectors']},ensure_ascii=False,indent=2))
