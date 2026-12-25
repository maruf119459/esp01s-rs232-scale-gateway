#!/usr/bin/env python3
"""Compile the parser/framer block taken directly from the .ino with g++ and test it."""
import pathlib, re, subprocess, sys, tempfile
ino = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else
      pathlib.Path(__file__).resolve().parent.parent / "firmware/V7_ESP01S_Scale_Bridge/V7_ESP01S_Scale_Bridge.ino")
s = ino.read_text(encoding="utf-8")
code = s[s.index("BEGIN PURE PARSER"):s.index("END PURE PARSER")]
code = code[code.index("*/") + 2:code.rindex("/*")]
code = re.sub(r"^/\*.*?\*/", "", code.strip(), count=1, flags=re.S)
main = r'''
static int n=0,bad=0;
static void P(const char*l,bool ok,double v=0,int d=0,const char*u=""){ParseResult r=parseWeightLine(l,1.0e6f);n++;
 bool g=r.ok==ok&&(!ok||(fabs(r.value-v)<1e-3&&r.decimals==d&&!strcmp(r.unit,u)));if(!g)bad++;printf("%s parse  [%s]\n",g?"PASS":"FAIL",l);}
static void F(const char*name,const char*in,int lines,int disc,const char*last){LineFramer f;memset(&f,0,sizeof f);int a=0,b=0;char L[LINE_BUF]="";
 for(;*in;in++){int r=framerPush(&f,*in);if(r==1){a++;strcpy(L,f.buf);}if(r==-1)b++;}n++;
 bool g=a==lines&&b==disc&&!strcmp(L,last);if(!g)bad++;printf("%s framer [%s]\n",g?"PASS":"FAIL",name);}
int main(){
 P("ST,GS,+  12.50 kg",true,12.5,2,"kg");P("1.63 kg",true,1.63,2,"kg");P("-0.05kg",true,-0.05,2,"kg");P("-   3.4 lb",true,-3.4,1,"lb");
 P("+150.00",true,150,2,"");P("US,NT,- ,  7.63 kg",true,7.63,2,"kg");P("0",true,0,0,"");P("12.345 KG",true,12.345,3,"kg");
 P("-",false);P("OL",false);P("ST,GS",false);P("",false);P("99999999 kg",false);P("1e5",true,1,0,"e");
 F("CRLF","1.63 kg\r\n1.64 kg\r\n",2,0,"1.64 kg");F("CR only","1.0\r2.0\r",2,0,"2.0");F("blank lines","\r\n\r\n5\r\n",1,0,"5");
 F("unterminated","1.63 k",0,0,"");
 F("over-length then valid","xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx9.99\r\n2.50 kg\r\n",1,1,"2.50 kg");
 printf("%d tests, %d failed\n",n,bad);return bad!=0;}
'''
head = "#include <cstdio>\n#include <cstdint>\n#include <cstring>\n#include <cstdlib>\n#include <cmath>\n#include <cctype>\nusing namespace std;\n#define LINE_BUF 64\n"
with tempfile.TemporaryDirectory() as t:
    c, e = pathlib.Path(t, "t.cpp"), pathlib.Path(t, "t.exe")
    c.write_text(head + code + main, encoding="utf-8")
    subprocess.run(["g++", "-std=c++11", "-o", str(e), str(c)], check=True)
    sys.exit(subprocess.run([str(e)]).returncode)
