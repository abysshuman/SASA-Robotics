const journal=[
 ['08.19','미션 구상과 로봇팔 첫 구동','로봇팔 조작법을 익히고 AI 제어와 자율주행을 더한 뒤 단계별 미션을 시도하기로 했다. Mirobot에 그리퍼를 연결해 티칭, 블록, Python 모드를 살펴보고 블루투스 티칭 펜던트로 블록을 옮겼다. SO-101은 절반 이상 조립했다.','explore'],
 ['08.26','직접 학습과 시뮬레이션 비교','실물에서 얻은 데이터의 적합성과 실험 시간·공간의 제약을 비교했다. 운동학과 PID, Sim2Real, YOLO, 6D 자세 추정, VLA, 물리 시뮬레이터, ROS 2로 발표 주제를 나눴다.','literature'],
 ['09.02','선행 연구 발표와 개발 환경 설치','발표 자료를 공유하고 MuJoCo 설치 설명에 맞춰 각자 필요한 도구를 설치했다. 운동학 발표 두 편과 선형대수, 비전, 시뮬레이터 관련 자료도 함께 정리했다.','literature'],
 ['09.09','활동 본문 없음','',''],
 ['09.16','SO-101 팔로워 설정','myCobot의 고장을 확인했다. SO-101 조립 중 모터 설정 순서를 놓쳐 분해가 필요한지 검토했다. 모터를 하나씩 연결해 ID를 부여하는 방법을 확인하고 팀의 개발 환경을 Conda로 맞추기로 했다.','arm/assembly'],
 ['09.23','활동 본문 없음','',''],
 ['09.30','리더와 팔로워 연결','팔로워 COM3, 리더 COM5를 확인하고 원격 조작 튜토리얼을 따라갔다. 이때 손목 회전축의 동작 문제가 보였다. 별도로 작업 계획 모델과 TurtleBot 통합 구조도 조사했다.','arm/teleop'],
 ['10.14','가상 지도 작성과 고정판 검토','WSL에 Gazebo, Cartographer, Nav2를 설치하고 TurtleBot3 Burger로 주변을 탐색했다. 실물에서는 로봇팔 베이스와 격자판의 구멍 간격이 맞지 않아 별도의 고정판을 검토했다.','navigation/map'],
 ['10.28','지도 저장과 통신 오류 추적','지도 파일을 저장한 뒤 RViz에서 로봇의 시작 위치와 방향을 지정했다. 로봇팔에서는 리더의 모터가 검색되지 않아 케이블과 보드를 바꿔 가며 점검했다. 라즈베리파이의 운영체제와 ROS 배포판도 확인했다.','navigation/nav2'],
 ['11.04','전원 오류와 LiDAR 연결 확인','다른 PC에서 다시 설정하는 중 리더 모터의 입력 전압 오류를 발견했다. 전원 어댑터를 확인하고 Rerun에서 손목 동작을 관찰했다. 기존 차체에는 LiDAR가 연결되지 않아 다른 TurtleBot으로 다시 시작했다.','modification/board'],
 ['11.11','통신 포트와 센서 토픽 점검','포트 검색과 시리얼 연결을 다시 시험했다. 실물 TurtleBot과 PC의 네트워크를 맞추고 ROS 토픽을 조회했지만 /scan을 확인하지 못했다. WSL 네트워크 설정도 점검했다.','modification/network'],
 ['11.18','중간 발표','로봇팔 조립과 튜토리얼 진행 과정을 발표했다. 같은 날짜에 녹화된 MuJoCo 영상에서 SO-101의 파지와 들어 올리기 동작을 볼 수 있다.','mujoco/video'],
 ['12.02','OMX 전환과 USB 장치 구분','SO-101의 상태가 좋지 않아 OMX를 시험했다. Windows에서 리더 COM8과 팔로워 COM7을 확인하고 WSL과 Docker를 사용했다. USB 장치를 하나씩 분리해서 리더와 팔로워를 구분했다.','arm/omx'],
 ['12.09','로봇팔 네 종류 비교','myCobot, Mirobot, LeRobot SO-101, OMX를 비교 항목으로 정리했다. WSL 환경을 다시 확인하기 위해 앞서 만든 ROS 2 발표 자료를 참조했다.','arm/compare']
];
const summaryText={
 explore:'카메라로 목표물을 찾아 이동한 다음, 로봇팔로 물체를 집으려면 무엇을 먼저 해결해야 할까? 프로젝트 루미나리는 이 질문에서 출발했다.',
 literature:'로봇팔의 좌표를 계산하는 방법부터 시뮬레이션에서 배운 동작을 실제 장치로 옮기는 문제까지, 팀이 조사하고 발표한 자료를 모았다.',
 mujoco:'처음에는 블록에 가까이 가는 것만 보상했다. 이후 손가락이 닫히는 시점과 접촉 형상을 바꾸면서, 물체를 집고 5 cm 이상 들어 3초 동안 버티는 과제로 확장했다.',
 navigation:'Gazebo에서 TurtleBot3 Burger를 움직이며 지도를 만들고, 저장한 지도를 Navigation2에서 불러와 목표 지점으로 이동하는 과정을 실습했다.',
 arm:'myCobot에서 시작해 Mirobot, SO-101, OMX를 차례로 다뤘다. 같은 동작을 구현할 때 기종마다 어떤 설정이 필요했고 어디에서 문제가 생겼는지 정리했다.',
 modification:'TurtleBot 위에 로봇팔을 올리기 위해 고정판의 치수, 센서 연결, 라즈베리파이와 PC 사이의 통신을 확인했다. 통합 구조는 설계 단계와 실물에서 확인한 부분을 나누어 기록했다.'
};
const R=k=>resources.find(r=>r.key===String(k));
const pdf=(...keys)=>keys.map(k=>media(R(k))).join('');
const pics=(...keys)=>'<div class="pics">'+keys.map(k=>media(R(k))).join('')+'</div>';
const fold=(name,inside,show=false)=>`<details ${show?'open':''}><summary>${name}</summary><div class="fold">${inside}</div></details>`;
const parts=(...keys)=>keys.map(k=>{const r=R(k);return fold(esc(r.src.split('/').pop())+' · '+esc(r.title),media(r))}).join('');
const table=(heads,rows)=>'<div class="tablebox"><table><thead><tr>'+heads.map(h=>'<th>'+h+'</th>').join('')+'</tr></thead><tbody>'+rows.map(row=>'<tr>'+row.map(c=>'<td>'+c+'</td>').join('')+'</tr>').join('')+'</tbody></table></div>';
const par=(...ps)=>ps.map(t=>'<p>'+t+'</p>').join('');
const linkto=(id,name)=>`<a class="ref" href="#${id}">${name}</a>`;
const ref=(url,title)=>`<a class="ref" target="_blank" rel="noopener" href="${url}">${title}</a>`;
const shell=(text,name='Ubuntu · Bash')=>code(text,name);
const pw=s=>shell(s,'Windows · PowerShell');
const docs=(...k)=>k.map(key=>fold(R(key).title+' · '+R(key).pages.length+'쪽',pdf(key))).join('');
const historyPart=(start,end)=>paper.history.slice(start,end).map(([title,rows],j)=>fold('<span id="rev'+(j+start)+'">'+title+'</span>',rows.map(l=>'<p>'+esc(l).replace(/^(V[0-9]+(?:-[A-Z])?)(?=[: ])/,'<strong>$1</strong>')+'</p>').join(''))).join('');
function sectionsFor(id){
 const p=paper;
 switch(id){
 case 'explore':return [
 ['start','연구의 출발점',par('처음 제안한 연구 주제는 ‘딥러닝 기반 이미지 인식을 활용한 자율 주행 로봇팔 통합 제어 시스템 연구’였다. 정해 놓은 좌표로 팔을 움직이는 티칭 방식에서 출발해 카메라로 목표를 찾고, 목표의 위치에 따라 이동 경로와 팔의 자세를 바꾸는 것이 목표였다.','팀은 먼저 Mirobot을 컴퓨터에 연결하고 그리퍼로 블록을 옮겨 봤다. 동시에 SO-101을 조립했다. 이후 시뮬레이터에서 로봇팔을 학습시키는 작업과 실물의 통신·구동 환경을 맞추는 작업을 나누어 진행했다.')],
 ['mission','미션과 연구 범위',table(['단계','처음 세운 계획','기록에서 확인한 범위'],[
 ['기본 조작','글씨 쓰기, 그림 그리기, 블록 쌓기, 체스','티칭 펜던트로 블록 이동, 리더와 팔로워 원격 조작'],
 ['물체 파지','시각 정보에 따라 물체를 집고 이동','MuJoCo에서 위치를 알고 있는 박스에 접근하고 파지·상승·유지 평가'],
 ['이동','지도 작성 후 로봇팔이 닿는 위치에 정차','Gazebo 지도 작성과 RViz 주행 실습, 실물의 센서 연결 점검'],
 ['응용 과제','실험 보조, 종이접기, 요리 등','초기 아이디어로 제안했다. 실제 수행 결과는 기록되어 있지 않다.']])],
 ['plan','실험 방식을 정한 과정',par('실제 로봇으로 시연을 수집하면 카메라 배치와 마찰 등 실험 환경의 특성이 데이터에 담긴다. 반면 반복에 필요한 시간과 공간이 제한되고, 잘못된 명령으로 부품이 손상될 수 있다. 두 번째 주에는 이 차이를 비교하고 물리 시뮬레이션을 먼저 검토했다.','제안서에서는 Fusion 360으로 작업별 말단 장치와 카메라 마운트를 설계하는 방안도 제시했다. 실제 제작 기록에서는 로봇팔 베이스의 구멍 간격과 격자판이 맞지 않는 문제가 먼저 나타났다.')+linkto('modification/mount','고정판 검토 내용 보기')],
 ['proposal','프로젝트 제안서',pdf(1)],
 ['progress','주차별 진행 과정',journalView()]];
 case 'literature':return [
 ['topics','발표 주제와 연결 관계',par('팀원마다 실험에 필요한 개념을 하나씩 맡았다. 목표 물체의 위치를 찾는 문제는 YOLO와 6D 자세 추정으로, 목표 좌표를 관절각으로 바꾸는 문제는 역운동학으로 나누었다. 제어와 시뮬레이션을 연결하는 과정에서는 PID, ROS 2, Sim2Real을 함께 검토했다.')+table(['주제','실험에서 확인할 질문'],[['순·역운동학과 PID','목표가 주어졌을 때 어느 관절을 얼마나 돌려야 하는가?'],['YOLO와 PoseCNN','물체가 어디에 있고 어떤 방향을 향하는가?'],['VLA와 작업 계획','지시와 카메라 영상을 어떤 행동으로 바꿀까?'],['MuJoCo와 Sim2Real','시뮬레이션에서 성공한 파지가 실물에서도 유지될까?'],['ROS 2','서로 다른 장치의 상태와 명령을 어떻게 주고받을까?']])],
 ['motion','운동학과 선형대수',par('순운동학은 각 관절의 각도에서 말단 위치와 자세를 계산한다. 역운동학은 반대로 목표 자세에서 관절각을 찾는다. 연속 회전은 적용 순서에 따라 결과가 달라지므로 기준 좌표계를 먼저 정해야 한다.')+pics(35,36)+fold('회전행렬과 동차변환 수식',p.motions)+docs(18,19,21)],
 ['vision','물체 탐지와 자세 추정',par('YOLO 실습은 데이터셋을 CSV로 살펴보고 Colab에서 YOLOv3로 물체를 검출하는 순서로 구성했다. 물체를 집기 위해서는 영상 속 검출 영역에서 더 나아가 물체의 위치와 방향을 알아야 하므로 6D 자세 추정 논문도 함께 다뤘다.')+docs(24,26)],
 ['planning','VLA와 작업 계획',par('조사 노트에서는 빨간 블록을 집는 작업을 예로 들었다. 어떤 물체를 먼저 집을지는 작업 계획 모델이 선택하고, 손목을 맞추고 손가락을 닫는 시점은 별도의 제어 정책이 결정하는 구조다. 이 부분은 통합 전에 검토한 아이디어다.')+docs(27)+fold('Gemini Robotics ER 2 조사 노트와 출력 예시',p.gemini)],
 ['transfer','시뮬레이션과 Sim2Real',par('시뮬레이션과 실물의 조명·마찰·관성·센서 잡음 차이를 어떻게 줄일지 조사했다. 이후 SO-101의 그리퍼 충돌 형상이 실제 파지와 얼마나 비슷한지가 실험의 쟁점이 됐다.')+docs(23,28)+fold('Sim2Real 조사 문서',p.sim2)+linkto('mujoco/history','그리퍼 접촉 모델 변경 과정 보기')],
 ['lerobot','LeRobot과 ROS 2',par('LeRobot에서는 사람이 리더를 움직여 시범을 보이고 팔로워의 관절 상태와 카메라 영상을 함께 기록한다. 이 데이터를 학습에 사용하고 정책을 팔로워에 적용하는 흐름을 조사했다. 아래는 조사 당시 살펴본 문서의 항목들이다.')+pics(37,38,39,40)+ref('https://huggingface.co/docs/lerobot/main/en/index','LeRobot 문서')+par('ROS 2는 카메라와 LiDAR, 주행 제어기 같은 독립적인 프로그램 사이에서 데이터를 교환하는 역할로 검토했다.')+linkto('navigation/ros','ROS 2 발표 내용과 실습 자료 보기')]];
 case 'arm':return [
 ['compare','로봇팔 네 종류 비교',table(['장치','진행한 작업','다음 선택에 영향을 준 문제'],[
 ['myCobot','라즈베리파이가 없는 기종의 상단과 하단 소프트웨어를 따로 설정했다.','초기 설정 오류를 해결한 뒤 하드웨어 고장이 확인되어 Mirobot으로 옮겼다.'],
 ['Mirobot','그리퍼를 연결하고 블루투스 티칭 펜던트로 블록을 옮겼다.','시리얼 통신 지연과 상태 피드백 범위를 고려해 LeRobot을 검토했다.'],
 ['SO-101','리더와 팔로워를 조립하고 원격 조작, 데이터 표시와 공개 정책을 시험했다.','손목 회전과 연결에 문제가 반복됐고 실물 파지가 안정적이지 않았다.'],
 ['OMX','Windows와 WSL에서 장치 두 대를 구분하고 Docker 환경을 구성했다.','설정 오류가 반복됐다. 최종 실물 파지 성공은 기록되지 않았다.']])],
 ['mirobot','myCobot과 Mirobot',par('myCobot은 상부와 하부에 설치할 소프트웨어가 서로 달랐다. 각각에 맞는 소프트웨어를 설치해 초기 연결 문제를 해결했지만, 이후 기기 자체의 고장으로 실험 대상을 바꿨다.','Mirobot은 제공된 소프트웨어에서 티칭과 블록, Python 제어 방식을 익힐 수 있었다. 다만 팀이 검토한 G-code 기반 시리얼 제어로는 시뮬레이터와 같은 주기로 명령을 전달하고 관절 상태를 수집하기 어려웠다. 위치와 관절각 중심의 명령으로 토크나 각속도를 얼마나 세밀하게 제어할 수 있는지도 문제였다.','반복 실험에 필요한 시간과 충돌 위험, 마찰과 모터 특성 차이까지 고려해 다음 실험에는 SO-101을 사용했다.')+ref('https://document.wlkata.com/','Mirobot 문서')+' · '+ref('https://docs.elephantrobotics.com/docs/mycobot_280_pi_en/1-ProductInformation/2.ProductParameter/2-ProductParameters.html','myCobot 사양 자료')],
 ['assembly','SO-101 조립과 모터 설정',par('팔로워를 절반 넘게 조립한 다음 모터 설정을 건너뛴 사실을 발견했다. 매뉴얼을 다시 보니 해당 단계는 각 모터에 ID를 부여하는 작업이었다. 모터를 하나씩 연결해 설정하는 방법을 확인했다.','팀원 간 환경을 맞추기 위해 Python 3.12 기반 Conda 환경을 만들고 LeRobot의 명령행 도구와 Feetech 지원 기능을 설치했다. 포트 번호는 실험 당시 PC에서 확인한 값이다.')+pw(p.so.slice(0,3).join('\n'))+pw([p.so[3],p.so[5]].join('\n'))+'<div id="connection" class="hw-note"><strong>연결할 때마다 진행한 절차</strong>'+par(hardwareNote)+'</div>'+fold('당시 터미널 명령과 설정 파일',pw([p.so[4],p.so[6]].join('\n'))+par('각 파일은 실험 당시 장치에서 생성한 설정값이다. 다른 장치의 기본값으로 사용할 수 없다.')+parts('c7','c8','c9'))],
 ['teleop','리더와 팔로워 원격 조작',par('연결 순서와 USB 위치를 바꿔도 해당 환경에서는 팔로워가 COM3, 리더가 COM5로 잡혔다. 다른 PC의 가동 메모에는 리더가 COM4로 적혀 있어 실행 전 포트 검색이 필요했다.','손목 회전축인 5번 모터가 기대한 범위로 움직이지 않았다. 화면에 관절 데이터를 표시해 손목 끝까지 돌렸을 때의 변화를 확인했다. 잠시 동작이 돌아와도 다시 문제가 나타났다.')+pw('conda activate lerobot\nlerobot-find-port\nlerobot-teleoperate --robot.type=so101_follower --robot.port=COM3 --robot.id=my_follower --teleop.type=so101_leader --teleop.port=COM5 --teleop.id=my_leader --display_data=true')+pics(10)+fold('데이터 재생 · ACT 학습 · 롤아웃 명령',par('가동 메모에 정리한 예시다. 카메라는 OpenCV 640 × 480, 30 fps로 설정했고 학습 명령에는 CUDA를 지정했다. 명령을 기록한 것만으로 학습 완료를 뜻하지 않는다.')+shell(p.op.join('\n\n'),'Windows · CMD'))],
 ['issues','모터 인식과 통신 오류',table(['증상','점검 과정과 결과'],[['모터 6개가 모두 누락됨','리더의 모델 번호 777을 예상했지만 검색 결과는 빈 사전이었다. 전원선과 데이터선을 바꾸고 보드와 모터를 분리해 원인을 좁혔다.'],['손목·그리퍼 동작 이상','기존 설정을 지우고 연결 절차를 다시 진행했다. 다른 PC에서 모터 ID를 설정할 때는 어댑터가 바뀐 탓에 입력 전압 오류도 나타났다.'],['COM5 열기 실패','포트를 검색한 후 Python으로 포트를 열었다 닫고 다시 조작했다. 재시도에서 동작했지만 근본 원인은 확정하지 못했다.']])+pw(p.port)+fold('모터 검색 오류 로그',code(p.err[0],'LeRobot · 9주차'))+fold('시리얼 포트 연결 오류 로그',code(p.err[1],'LeRobot · 11주차'))],
 ['policy','LeLab과 공개 정책 시험',par('정책을 Python 모듈로 추가하는 방법을 검토하고 폴더 구조를 만들었다. 이후 명령행 조작이 어려워 브라우저에서 실행되는 LeLab을 사용했다.')+pw(p.lab)+par('카메라 케이블이 하나 부족해 외부 카메라 한 대와 노트북 카메라를 함께 사용했다. 공개된 ACT 정책을 불러오자 팔은 움직였지만 물체를 제대로 집지 못했다. 모델이 학습한 파란색 물체와 카메라 배치 등 시험 환경이 달라 원인을 하나로 특정하기 어려웠다.')+ref('https://huggingface.co/Gowshigan/so101_act_pick-and-place_v3','시험에 사용한 ACT 정책')],
 ['omx','OMX와 WSL 연결',par('13주차에는 OMX로 장치를 바꿨다. Windows에서 리더와 팔로워는 각각 COM8과 COM7이었다. WSL로 USB 장치를 전달하고 OpenManipulator의 Docker 환경을 실행했다.')+pw(p.omx.slice(0,2).join('\n'))+shell(p.omx.slice(2).join('\n'))+par('장치 목록만으로 어느 쪽이 리더인지 판단하기 어려워 하나씩 분리했다. 해당 세션에서는 리더가 0번, 팔로워가 1번이었다. 이후에도 오류가 반복돼 다른 LeRobot 사용을 검토했다.')+ref('https://docs.robotis.com/docs/systems/omx/quick_start_guide/setup_hardware','OMX 하드웨어 설정 문서')]];

 case 'navigation':return [
 ['video','RViz 주행 영상',pdf(16)+par('먼저 가상 공간에서 지도를 작성했다. 영상에 보이는 지도 기반 주행과 실제 라즈베리파이에서 센서 데이터를 받아오는 작업은 별도로 진행했다.')+linkto('modification/network','실물의 /scan 수신 문제 보기')],
 ['ros','ROS 2와 WSL',par('Windows에서 WSL의 Ubuntu 22.04를 열어 ROS 2 Humble을 사용했다. 여러 노드가 같은 토픽을 통해 데이터를 교환하는지 talker와 listener로 확인한 뒤 Turtlesim을 실행했다.')+pw('wsl -l -v\nwsl -d Ubuntu-22.04')+shell('source /opt/ros/humble/setup.bash\nros2 run demo_nodes_cpp talker','터미널 1 · 메시지 발행')+shell('source /opt/ros/humble/setup.bash\nros2 run demo_nodes_cpp listener','터미널 2 · 메시지 구독')+pics(70,71)+fold('발표 노트 · 노드와 토픽, 설치와 Turtlesim',p.ros)+fold('Talker / Listener 실습 설명',p.talk)+pics(72,73,74,75,76)],
 ['setup','시뮬레이터와 패키지',table(['구성 요소','연구에서 맡은 역할'],[['ROS 2 Humble','노드 실행, 주제별 메시지 송수신과 장치 간 통신'],['Gazebo 11.10.2','TurtleBot3 Burger와 장애물이 있는 가상 월드 실행'],['Cartographer ROS','스캔 데이터를 이용한 위치 추정과 지도 작성'],['Navigation2 · Nav2','저장된 지도를 불러와 주행 경로를 계획하고 추종'],['RViz','레이저 스캔, 지도, 위치와 방향 확인'],['Git · colcon','소스 저장소 복제와 ROS 작업 공간 빌드']])+shell('sudo apt update\nsudo apt install -y ros-humble-gazebo-*\ngazebo --version\nsudo apt install -y ros-humble-cartographer ros-humble-cartographer-ros\nsudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup\nsudo apt install -y python3-colcon-common-extensions git')],
 ['workspace','TurtleBot3 작업 공간',par('ROS 환경을 불러온 다음 배포판이 humble인지 확인했다. src 폴더에는 DynamixelSDK와 메시지, 로봇 패키지, 시뮬레이션 패키지 네 저장소를 내려받았다.')+shell('source /opt/ros/humble/setup.bash\necho $ROS_DISTRO\nmkdir -p ~/turtlebot3_ws/src\ncd ~/turtlebot3_ws/src\n'+p.tb[0]+'\nls')+shell('cd ~/turtlebot3_ws\ncolcon build --symlink-install\nsource ~/turtlebot3_ws/install/setup.bash\nexport TURTLEBOT3_MODEL=burger\nexport ROS_DOMAIN_ID=30\nros2 launch turtlebot3_gazebo empty_world.launch.py')+pics(12,13)],
 ['map','세 터미널로 지도 작성',par('첫 번째 터미널에서 빈 월드 대신 장애물이 있는 월드를 열었다. 두 번째 터미널에서는 시뮬레이터의 시간을 사용해 Cartographer를 실행했다. 세 번째 터미널에서 로봇을 키보드로 움직이며 RViz에 벽과 장애물이 나타나는지 확인했다.')+p.tb.slice(1,4).map((s,i)=>shell(s,['터미널 1 · Gazebo','터미널 2 · Cartographer','터미널 3 · 키보드 조종'][i])).join('')+pics(14)+par('주변을 모두 탐색한 뒤 키보드 조작만 종료했다. 지도 저장이 끝날 때까지 Gazebo와 Cartographer는 켜 두었다.')],
 ['nav2','지도 저장과 자율주행',shell(p.tb[4],'터미널 4 · 지도 저장')+par('map.pgm 이미지와 map.yaml 설정 파일을 확인한 후 Cartographer와 Gazebo를 종료했다. 같은 월드를 다시 열고 이번에는 Cartographer 대신 Navigation2에서 저장한 지도를 불러왔다.')+shell(p.tb[5],'터미널 1 · 월드 재실행')+shell(p.tb[6],'터미널 2 · Navigation2')+pics(15)+par('RViz의 2D Pose Estimate에서 실제 시작점에 해당하는 위치를 클릭하고 로봇이 바라보는 방향으로 드래그했다. 위치와 방향을 모두 지정해야 가상 월드의 자세와 지도 위의 초기 추정을 맞출 수 있다.')]];
 case 'modification':return [
 ['resources','차체와 센서 배치',pics('robot')],
 ['mount','격자판과 고정 방식',par('8주차에 로봇팔을 격자판에 결합하려고 했지만 나사 크기와 구멍 간격이 모두 맞지 않았다. 로봇팔 베이스를 다시 설계하는 방법과 MDF 또는 합판에 두 부품의 구멍 위치를 함께 가공하는 방법을 검토했다. 길이가 충분한 M4 볼트도 없어 구매 목록에 추가했다.')+table(['구매 목록','수량','기록 단가'],[['앱코 APC925 QHD 웹캠','2대','43,000원'],['M4 × 30 mm 볼트','20개','90원'],['M4 × 40 mm 볼트','15개','110원']])+par('구매 목록에 적은 수량과 단가다. 어떤 고정판을 최종 제작했고 어떤 볼트를 사용했는지는 기록으로 확인되지 않는다.')],
 ['board','라즈베리파이와 LiDAR',par('9주차에 라즈베리파이를 모니터에 연결했다. 초기 부팅 중 커널 패닉을 겪은 뒤 로그인 환경을 복구하고 버전과 아키텍처를 확인했다. 다음 주에는 사용 중인 차체의 LiDAR가 연결되지 않은 것을 확인하고 센서가 갖춰진 다른 TurtleBot으로 바꿨다.')+table(['항목','확인한 환경'],[['운영체제','Ubuntu 22.04.5 LTS · Jammy'],['아키텍처','aarch64 / arm64'],['ROS 배포판','Humble'],['모델 설정','Burger · LDS-01']])+shell('sudo apt install -y git python3-argcomplete python3-colcon-common-extensions libboost-system-dev build-essential libudev-dev\nsudo apt install -y ros-humble-hls-lfcd-lds-driver ros-humble-turtlebot3-msgs ros-humble-dynamixel-sdk ros-humble-xacro')+par('첫 묶음은 소스 관리, 자동 완성, 빌드와 장치 접근에 사용했다. 두 번째는 레이저 거리 센서 드라이버, TurtleBot3 메시지, 다이나믹셀 SDK, 로봇 기술 파일 처리 도구다.')+ref('https://docs.robotis.com/docs/systems/turtlebot3/quick_start_guide/sbc_setup','ROBOTIS SBC 설정 자료')],
 ['network','PC와 센서 토픽 연결',par('PC와 라즈베리파이가 서로 다른 무선 네트워크에 연결돼 있었다. 두 장치를 같은 네트워크에 두고 ROS_DOMAIN_ID와 ROS_LOCALHOST_ONLY 설정을 맞췄다. 아래 명령은 연결 후 사용한 기록이다.')+shell(p.tb[7],'라즈베리파이 · bringup')+shell('source /opt/ros/humble/setup.bash\nexport TURTLEBOT3_MODEL=burger\nexport ROS_DOMAIN_ID=30\nexport ROS_LOCALHOST_ONLY=0\nros2 daemon stop\nros2 topic list','PC · WSL')+par('PC에서 /scan이 나타나지 않아 WSL과 Windows 버전, 네트워크 미러 모드 설정을 확인했다. 11주차 노트가 /scan 미수신 상태에서 끝나므로 실물 주행에 성공했다고 판정하지 않았다.')+fold('WSL 점검 기록',pw('wsl --version\nGet-ComputerInfo | Select-Object WindowsProductName, OsVersion, OsBuildNumber')+code('[wsl2]\nnetworkingMode=mirrored','.wslconfig · 검토한 설정'))],
 ['design','통합 시스템 구상',par('7주차에 정리한 개발 계획은 작업 지시를 인식하고, 로봇팔이 닿을 위치까지 주행한 뒤 파지 정책을 실행하는 구조다. 아래는 당시 작성한 패키지 설계안이다.')+code(p.structure,'mobile_manipulator_ws · 계획')+ref('https://huggingface.co/docs/lerobot/lekiwi','LeKiwi 참고 문서')+' · '+ref('https://classes.cs.uchicago.edu/archive/2022/fall/20600-1/physical_turtlebots.html','TurtleBot 실물 실습 자료')]];
 case 'mujoco':return [
 ['video','SO-101 실험 영상',pdf(32)+par('이 영상은 블록 바로 앞의 고정 자세에서 시작하는 데모다. V18 LSTM이 먼저 그리퍼를 닫고 V24 SAC가 블록을 들어 올려 유지한다. 왼쪽 위에 표시되는 GRASP, LIFT/HOLD, SUCCESS와 유지 시간을 따라가면 두 정책이 연결되는 지점을 볼 수 있다.')],
 ['result','성공 조건과 평가 결과',par('고정 자세 데모의 성공 조건은 블록이 5 cm 이상 올라가고 바닥에서 떨어진 상태로 양쪽 손가락 접촉을 유지하는 것이다. 상대 위치 오차 10 mm 이내와 관절 제한 조건까지 150 RL 스텝, 즉 3초 동안 연속으로 만족해야 한다. 도중에 관절 제한을 벗어나면 카운터가 초기화된다.')+table(['평가 묶음','기록된 결과','해석'],[
 ['고정 파지 직전 자세','8 / 8','학습 5/5, 검증 1/1, 최종 시험 2/2. 지정된 조건의 재현 결과다.'],['별도 무작위 위치','28 / 48','V27-G의 비교 실험에서 3초 유지는 31건, 접근 안전 조건까지 충족한 경우는 28건이었다.'],['개발 위치 접근','59 / 60','대체 목표와 국소 정렬 보정 적용 후 접근 단계의 결과다.'],['V29-E','57 / 60','엄격한 유지 기준은 57건, 전 과정에서 관절 위반이 없는 유지는 56건이었다.'],['V29-G','56 / 60','56건 모두 관절 위반 없이 유지했다. 닫기 전 비의도 접촉은 0건이었다.']])+'<div class="hw-note">평가마다 시작 자세와 위치 집합이 다르다. 개발 위치 60개에서 얻은 결과는 새 위치나 실물에서의 성공률로 해석할 수 없다.</div>'],
 ['env','터미널과 라이브러리',par('초기 실험은 Windows PowerShell의 C:\\PBR에서 진행했다. 공유용 데모는 Windows x64와 Python 3.12.9에서 검증한 버전을 requirements.txt에 고정했다. 아래 버전은 이 데모를 기준으로 한다.')+table(['패키지','버전','용도'],[['mujoco','3.12.0','XML 모델 로드, 접촉 계산, 물리 스텝과 뷰어'],['torch','2.13.0','V18 순환 신경망과 정책 추론'],['stable-baselines3','2.9.0','SAC 학습, 저장된 정책 로드, 환경 검사'],['gymnasium','1.3.0','관측·행동 공간과 reset, step 인터페이스'],['numpy','2.5.2','관절 배열, 상대 위치, 거리와 정규화 계산']])+par('초기 코드의 pathlib는 경로를 관리하고 argparse는 학습 스텝을 받는다. time은 화면 재생 속도 조절에, Windows의 msvcrt는 키 입력에 사용했다. so101_env는 프로젝트에서 작성한 모듈이다.')+pw('cd C:\\PBR\n.\\.venv\\Scripts\\Activate.ps1\npython -c "import mujoco, gymnasium, stable_baselines3; print(\'OK\')"')+linkto('mujoco/demo','저장된 정책으로 데모를 실행하는 방법')],
 ['model','모델과 수동 조작',par('scene.xml을 읽어 관절 범위와 액추에이터 이름을 확인했다. 말단 위치는 gripperframe 사이트에서 읽었다. lift_scene.xml에는 SO-101 모델과 블록을 함께 두었다. 상자의 size는 각 축의 절반 길이이므로 0.025, 0.015, 0.020은 전체 크기 5 × 3 × 4 cm에 해당한다.')+code(p.limits,'관절별 범위 · rad')+par('각 관절을 따로 움직인 뒤 그리퍼 제어값의 낮은 쪽은 닫힘, 높은 쪽은 열림에 해당함을 확인했다. 이후 수동 조작기로 파지 직전의 자세를 탐색했다.')+code(p.controls,'수동 조작 키')+parts('c4','c10','c12','c14','c17','c20')],
 ['reach','초기 도달 과제와 SAC',par('관측은 관절 위치 6개, 관절 속도 6개, 그리퍼·블록·두 물체의 상대 위치 각 3개로 총 21차원이다. 행동은 어깨 2축, 팔꿈치, 손목 2축, 그리퍼에 대응하는 6개 값이다. 초기 도달 환경에서는 그리퍼를 열린 상태로 고정했다.')+code('progress = previous_distance - distance\nreward = -5.0 * distance + 20.0 * progress - 0.001 * np.sum(action ** 2)\nif distance < 0.035:\n    reward += 20.0','도달 과제 · 보상식 요약')+par('거리가 짧을수록, 직전보다 블록에 더 가까워질수록 보상이 커진다. 큰 행동에는 제곱합에 비례한 비용을 부여했다. 3.5 cm 안에 들어오면 성공으로 종료하므로 이 단계의 성공만으로는 물체를 집었는지 알 수 없다.')+table(['SAC 설정','기록값'],[['정책과 학습률','MlpPolicy · 0.0003'],['리플레이 버퍼와 학습 시작','200,000개 · 5,000스텝'],['배치와 할인율','256 · 0.99'],['첫 학습','20,000스텝 · 블록 위치 무작위화']])+pw('cd C:\\PBR\\rl\npython check_env.py\npython train_reach.py --steps 20000\npython eval_reach.py')+fold('노트에 적힌 예상 출력',code(p.checkresult,'환경 검사')+code(p.trainresult,'SAC 로그 예시'))+parts('c22','c23','c26','c29')],
 ['history','V1–V26 파지 실험',par('그리퍼를 닫는 동작에 보상을 더하자 물체에 닿기 전에 손가락을 닫았다. 반대로 상승량을 크게 보상하자 블록을 던지는 동작도 나타났다. 팀은 보상식 외에 충돌 형상, 행동의 범위, 관절 속도 정규화와 제어 이력을 차례로 바꿨다.','V9 이후 단일 볼록 껍질을 CoACD 복합 충돌 형상으로 바꾸고 noslip_iterations를 3으로 설정했다. 시범 궤적에서는 블록을 약 8.5 cm 들어 3초간 유지할 수 있었다. 정책을 학습시킨 뒤에는 파지와 상승에 각각 다른 모델을 채택했다.')+historyPart(0,4)+ref('https://arxiv.org/abs/1806.10293','참고 논문 · QT-Opt')],
 ['random','V27–V29 무작위 위치',par('HOME에서 시작하면 파지 위치까지 손목을 정렬하는 문제가 추가된다. 역기구학과 경로 계획을 기준으로 삼고, 시범을 모방한 정책과 잔차 SAC를 같은 조건에서 비교했다. 시범 행동을 잘 예측해도 연속 제어에서는 작은 오차가 누적됐다.','V29-G는 손가락이 닫히기 전에 생기던 간섭을 60건 중 50건에서 0건으로 줄였다. 하지만 닫힌 뒤 손가락과 박스, 박스와 바닥 사이에 깊은 겹침이 남았다. 유지 성공과 물리적 타당성을 따로 확인해야 하는 이유다.')+historyPart(4,14)],
 ['demo','데모 파일과 재생 방법',par('Notion에 첨부된 기존 데모 파일이다. 블록에 접근하는 후속 버전은 포함하지 않으며, 모델을 새로 학습하지 않고 저장된 정책을 CPU에서 재생한다.')+'<div class="actions"><a class="btn selected" download href="./media/SO101_Demo.zip">SO101_Demo 원본 · 10.5 MB</a><a class="btn" download href="./media/README.md">README.md</a></div>'+p.demotext],
 ['resources','데모 소스 코드',par('공유용 패키지에 들어 있는 실행 진입점, 정책과 환경, 평가 모듈이다. 초기 도달 과제의 코드는 앞의 모델과 SAC 항목에 정리했다. 파일을 개별적으로 읽을 수 있고, 실행 시에는 원래 폴더 구조가 필요하다.')+parts(...resources.filter(r=>r.key.startsWith('demo-')).map(r=>r.key))],
 ['next','남은 문제와 후속 계획',par('아래 아홉 항목은 실험 노트에 적힌 후속 작업이다. 실물에서 검증을 마친 결과와 구분했다.')+p.future.map(t=>{let h=t.match(/<strong>(.*?)<\/strong>/);return fold(h?.[1]||'계획',t.replace(/<p><strong>.*?<\/strong><\/p>/,''))}).join('')]];
 }
}
function journalView(){
 return '<div class="journal">'+journal.map(([date,title,body,page],i)=>`<div class="week" id="week${i+1}"><div><strong>${i+1}주차</strong><small>2026.${date}</small></div><div><h3>${title}</h3>${body?par(body)+linkto(page,topics.find(t=>t.id===page.split('/')[0]).title+' 보기'):par('달력에 날짜만 남아 있다.')}</div></div>`).join('')+'</div>'
}
