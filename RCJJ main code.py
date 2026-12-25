# =====================================================================
# RCJJ Rescue Line Entry 2026/LEGO SPIKE Prime(SPIKE App 3, MicroPython)
# main.py  ver.1.0.2
#
#※ 実機未検証。 SPIKE API の呼び出しは「3. ハードウェア層」に集約してあります。
#※ 値が「TODO実測」と書かれた設定は仮値です。必ず実機で測って書き換えてください。
#※ 1.0.2: 前進方向が逆だった件を修正(SIGN_L/SIGN_R を反転)。ロボット写真から
#        センサー間隔・旋回中心・ロボット長を再計算(「写真より」と書いた値)。
#
#構成(この1ファイルの中):
#    1. 設定値 CFG            (校正・調整はここだけ触る)
#    2. 共通関数
#    3. ハードウェア層        (モーター/LED/ボタン/表示)
#    4. センサー処理 Sensors(反射率・銀・バンパー・被災者の色)
#    5. 自己位置 Pose        (ジャイロ+エンコーダ、ジャイロ異常時の代替)
#    6. Robot                (走行プリミティブ/状態遷移/救助ゾーン/脱出)
#    7. 診断モード/起動処理
#
#座標・角度の約束:
#    ・角度は度。反時計回り(左旋回)が正。
#    ・ロボット座標: 前が+、左が+。センサー位置 X は「右が+」(X_L は負)。
#    ・速度の単位は モーター角速度 deg/s。距離は mm(DEG_PER_MM で換算)。
# =====================================================================
import time
import math
from hub import port, motion_sensor, light, light_matrix, button
import motor
import color_sensor
import force_sensor
import color


# 起動モード: "RUN"(通常) / "DIAG_SENSOR" / "DIAG_MOTOR" / "DIAG_TURN"
MODE = "RUN"




# =====================================================================
# 1. 設定値
# =====================================================================
class CFG:
   VERSION = "1.0.2"
   DEBUG = False                # True でprint多め(大会では False)


   # ---- ポート ----------------------------------------------------
   P_MR = port.A                # 右モーター
   P_ML = port.B                # 左モーター
   P_CS_R = port.C                # 右カラーセンサー
   P_CS_L = port.D                # 左カラーセンサー
   P_CS_C = port.E                # 中央(前方)カラーセンサー
   P_BUMP = port.F                # バンパー(フォースセンサー)


   # ---- 駆動 ------------------------------------------------------
   # 前進=バンパー側へ進む符号。1.0.0 では (+1,-1) で前後が逆だったため反転した。
   # モーターは左右とも軸が外向き(ミラー配置)なので、左右の符号は必ず逆になる。
   SIGN_L = -1                    # 左モーター(B)
   SIGN_R = 1                    # 右モーター(A)
   DEG_PER_MM = 3.8            # TODO実測: モーター1deg = 1/DEG_PER_MM mm (DIAG_MOTORで測る)
   TRACK_EFF_MM = 210.0        # 写真より履帯中心間≒175mm×滑り係数1.2。DIAG_TURNで補正値を出す
   V_LIMIT = 900                # モーター速度の絶対上限 deg/s
   LOOP_MS = 10                # 制御周期


   # ---- ジャイロ --------------------------------------------------
   YAW_SIGN = 1                # 左旋回で角度が減る場合は -1
   AUTO_YAW_SIGN = True        # エンコーダ方位と逆向きなら自動で YAW_SIGN を反転する
   START_SIGN_CHECK = True        # スタート直後に左右へ約20°ずつ回してジャイロの向きを確認する(約1秒)
   CHECK_V = 400                # その時の旋回速度 deg/s
   CHECK_MS = 400
   GYRO_JUMP_DEG = 45.0        # 1周期でこれ以上跳ぶ値は異常
   GYRO_GLITCH_MAX = 5            # 連続異常でジャイロ無効→エンコーダ代替
   KH = 3.0                    # 直進の方位保持ゲイン (deg/s per deg)
   KH_MAX = 160.0
   KT = 6.0                    # 旋回の比例ゲイン
   V_TURN_MAX = 350
   V_TURN_MIN = 90
   TURN_TOL_DEG = 2.0
   TURN_TIMEOUT_MS = 6000
   TURN_STALL_MS = 1500        # この時間ジャイロが動かなければジャイロ凍結とみなす


   # ---- センサー幾何(右が+ のX, mm) ----------------------------------
   X_L = -21.0                    # 写真より: 左右センサー中心間≒42mm
   X_R = 21.0
   AXLE_TO_C_MM = 110.0        # 写真より: 履帯接地面の中心(旋回中心)→中央センサー
   C_AHEAD_MM = 29.0            # 写真より: 中央センサーは左右センサーより約29mm前
   BUMPER_TIP_MM = 155.0        # 写真より: 旋回中心→バンパー先端
   REAR_MM = 97.0                # 写真より: 旋回中心→車体後端
   # TODO実測: センサー下面の床からの高さ(mm)。写真では判別できない。5〜10mm推奨
   SENSOR_FAIL_MAX = 20        # センサー読取失敗の連続許容回数


   # ---- 校正の既定値(ウィザードで上書き) ----------------------------
   DEF_WHITE = 70
   DEF_BLACK = 10
   DEF_WHITE_GR = 0.34            # 白床のG比率(g/(r+g+b))
   DEF_GREEN_TH = 0.395        # 緑シール判定のG比率しきい値(未校正時)
   SILVER_DELTA = 4            # 銀=白+この値以上(未校正時)
   SILVER_MIN_DIFF = 4            # 校正した銀と白の差がこれ未満なら未校正扱い


   # ---- ライントレース --------------------------------------------
   V_NORMAL = 500
   V_SLOW = 300
   V_RAMP = 350
   RAMP_PITCH_DEG = 6.0
   KP = 14.0                    # TODO調整: 位置誤差(mm)→ステア(deg/s)
   KI = 0.0
   KD = 1.0
   STEER_MAX = 700
   W_SIDE = 1.0                # 左右センサーの重み
   W_CENTER = 0.6                # 中央センサーの重み
   LINE_MIN_SUM = 0.08            # 重み付き黒量の合計がこれ未満ならライン無し扱い
   E_SLOW_MM = 15.0            # |誤差|がこれで V_SLOW まで減速
   LOST_DARK = 0.22            # 全センサーの黒さがこれ未満=ライン無し
   LOST_MS = 50                # その状態が続いたらロスト
   USE_C_EDGE = True            # 左右が白で中央だけ部分的に黒の時、ずれ量を推定する
   C_EDGE_MM = 8.0                # 中央センサーが白に寄るほど、この量までずれているとみなす
   EDGE_SIDE_MAX = 0.15        # 左右がこれ未満なら「左右は白」
   ALLOW_REVERSE = True        # 急カーブで内側トラックの逆転を許す
   V_REV = 250


   # ---- ギャップ / ライン復帰 --------------------------------------
   V_GAP = 300
   LOST_ADVANCE_MM = 110        # ロスト後まず直進する距離(旋回中心がロスト点に来る量=AXLE_TO_C)
   GAP_MAX_MM = 250            # ルール最大20cm(+10%公差)+余裕。ロスト点からの上限
   SEARCH_DEG = 100            # 旋回してラインを探す角度(左右それぞれ)
   V_PIVOT = 250
   FOUND_DARK = 0.55            # この黒さ以上でラインを見つけたとみなす
   FOUND_COUNT = 2
   PIVOT_TIMEOUT_MS = 5000


   # ---- 障害物 ----------------------------------------------------
   BUMP_FORCE = 0                # 0: pressed()を使う / >0: force()がこの値以上
   BUMP_CONFIRM_MS = 40
   BUMP_PITCH_IGNORE_DEG = 10.0# 傾斜中はバンパー無視(障害物は傾斜路の近くに置かれない)
   BACK_MM = 70                # 壁にバンパーが当たった位置からの後退量(旋回の半径≒175mmを確保)
   V_BACK = 250
   V_AVOID = 350
   AVOID_SIDE = 0                # 0=自動(交互) / 1=左 / -1=右
   AVOID_FIRST = 1                # 自動時の最初の回避方向
   AVOID_SIDE_MM = 250            # 横へ避ける距離(障害物の半幅+車体半幅116mm+余裕。タイル幅300mm以内)
   OBST_PASS_MM = 450            # 障害物の横を通過する距離(後退70+接触位置155+奥行+車体半長+余裕)
   OBST_EXTRA_PASS_MM = 120    # 戻り際に障害物へ当たった時、追加で進む距離
   AVOID_RETRY = 3
   AVOID_EXTRA_MM = 80            # 通過中に当たった時、横へ追加で避ける距離
   RETURN_MAX_MM = 450            # ライン再取得のために進む上限


   # ---- 救助ゾーン入口(銀テープ) -----------------------------------
   SILVER_C_COUNT = 3            # 中央センサーが連続で銀を見た回数
   SILVER_VERIFY_MM = 90        # 銀を見てから左右センサーでも確認する距離
   SILVER_LR_COUNT = 2
   ZONE_ENTER_MM = 260            # 銀検知(中央センサー)から進む距離。後端(C+約210mm)+テープ幅+余裕


   # ---- 救助ゾーン探索 --------------------------------------------
   V_SEARCH = 380
   LANE_MM = 90                # 探索レーン間隔(TODO実測: センサー幅-重なり)
   LANE_MAX_MM = 1500            # 1レーンの最大距離
   MAX_LANES = 20
   SEARCH_FIRST_SIDE = 1        # 最初にレーンをずらす側(1=左 / -1=右)
   SEARCH_MAX_MS = 200000        # ゾーン内探索の時間上限
   EXIT_RESERVE_MS = 45000        # 全体時間の残りがこれ未満なら探索を打ち切って脱出へ
   RUN_MAX_MS = 450000            # 得点走行の最大時間(競技は調整込み8分)
   EXIT_WITHOUT_VICTIM = False    # 被災者0体でも脱出する(ルール上は競技進行停止になる)
   SECOND_PASS = True            # 1回目で見つからなければ直交方向にもう一度探索


   # ---- 被災者の検知・識別 ------------------------------------------
   VICT_ANOM_DARK = 0.20        # この黒さ以上のセンサーがあれば色判定を行う
   VICT_CONFIRM = 3            # 連続一致回数
   VICT_RECHECK = 6            # 停止後の再確認サンプル数
   VICT_RECHECK_OK = 4            # その内、一致が必要な数
   MIN_RGB_SUM = 150            # 緑判定に必要な最低の明るさ(r+g+b)
   G_OVER_R = 1.12                # 緑判定: g > r * この値
   BLACK_DARK = 0.65            # 黒シール判定の黒さ
   VICT_DEDUP_MM = 110            # 同じ被災者とみなす距離


   # ---- 脱出 ------------------------------------------------------
   EXIT_CLEAR_MM = 260            # 銀検知後、ロボット全体が出るまで進む距離(写真より後端まで約210mm)
   EXIT_PROBE_STEP_MM = 80
   EXIT_PROBE_N = 3


   # ---- 表示 ------------------------------------------------------
   UI_MATRIX = True            # 走行前の操作表示にハブのマトリクスを使う




def log(*a):
   if CFG.DEBUG:
       print(*a)




# =====================================================================
# 2. 共通関数
# =====================================================================
CS_PORTS = (CFG.P_CS_L, CFG.P_CS_C, CFG.P_CS_R)# 添字 0=L 1=C 2=R
DEG2RAD = 0.017453292519943295
RAD2DEG = 57.29577951308232




class RunError(Exception):
   pass




def clamp(v, lo, hi):
   if v < lo:
       return lo
   if v > hi:
       return hi
   return v




def wrap180(a):
   while a > 180.0:
       a -= 360.0
   while a <= -180.0:
       a += 360.0
   return a




def now():
   return time.ticks_ms()




def since(t0):
   return time.ticks_diff(time.ticks_ms(), t0)




def pause(ms):
   time.sleep_ms(int(ms))




# =====================================================================
# 3. ハードウェア層 (SPIKE App 3 API はここだけ)
# =====================================================================
def drive(vl, vr):
   """左右の速度(deg/s)。前進が正。上限でクリップ。"""
   lim = CFG.V_LIMIT
   vl = clamp(vl, -lim, lim)
   vr = clamp(vr, -lim, lim)
   motor.run(CFG.P_ML, int(vl * CFG.SIGN_L))
   motor.run(CFG.P_MR, int(vr * CFG.SIGN_R))




def stop_all():
   """左右モーターを必ず止める(片方が失敗しても両方試す)。"""
   for _ in range(2):
       for p in (CFG.P_ML, CFG.P_MR):
           try:
               motor.stop(p)
           except Exception:
               pass




def enc_l():
   return motor.relative_position(CFG.P_ML) * CFG.SIGN_L




def enc_r():
   return motor.relative_position(CFG.P_MR) * CFG.SIGN_R




def lamp(c):
   """競技用ランプ = ハブ中央ボタンのLED。'R' 赤 / 'G' 緑 / None 消灯"""
   try:
       if c == "R":
           light.color(light.POWER, color.RED)
       elif c == "G":
           light.color(light.POWER, color.GREEN)
       else:
           light.color(light.POWER, color.BLACK)
   except Exception:
       pass




def matrix_clear():
   try:
       light_matrix.clear()
   except Exception:
       pass




def matrix_show(points):
   """points: [(x,y),...] を点灯。走行前の操作表示専用。"""
   if not CFG.UI_MATRIX:
       return
   try:
       light_matrix.clear()
       for (x, y) in points:
           light_matrix.set_pixel(x, y, 100)
   except Exception:
       pass




def wait_press():
   """左('L')か右('R')ボタンが押されて離されるまで待つ。"""
   while True:
       l = button.pressed(button.LEFT)
       r = button.pressed(button.RIGHT)
       if l or r:
           while button.pressed(button.LEFT) or button.pressed(button.RIGHT):
               pause(20)
           pause(100)
           return "L" if l else "R"
       pause(20)




# =====================================================================
# 4. センサー処理
# =====================================================================
class Cal:
   """校正値。ウィザードで更新。添字 0=L 1=C 2=R"""


   def __init__(self):
       self.white = [CFG.DEF_WHITE] * 3
       self.black = [CFG.DEF_BLACK] * 3
       self.silver = [None, None, None]
       self.white_gr = [CFG.DEF_WHITE_GR] * 3
       self.green_gr = None


   def silver_th(self, i):
       w = self.white[i]
       s = self.silver[i]
       if s is None or (s - w) < CFG.SILVER_MIN_DIFF:
           th = w + CFG.SILVER_DELTA
       else:
           th = w + (s - w) * 0.5
       return min(th, 100)


   def green_th(self, i):
       if self.green_gr is None:
           return CFG.DEF_GREEN_TH
       w = self.white_gr[i]
       return max(w + (self.green_gr - w) * 0.5, w + 0.02)




class Sensors:
   def __init__(self, cal):
       self.cal = cal
       self.fail = 0
       self.last = (50, 50, 50)
       self.bump_since = None
       self.bump_fail = 0


   def raw(self):
       """(L,C,R)の反射率 0-100。失敗が続けば RunError。"""
       try:
           l = color_sensor.reflection(CFG.P_CS_L)
           c = color_sensor.reflection(CFG.P_CS_C)
           r = color_sensor.reflection(CFG.P_CS_R)
           if l < 0 or c < 0 or r < 0 or l > 100 or c > 100 or r > 100:
               raise ValueError("range")
           self.fail = 0
           self.last = (l, c, r)
       except Exception:
           self.fail += 1
           if self.fail > CFG.SENSOR_FAIL_MAX:
               raise RunError("SENSOR_FAIL")
       return self.last


   def dark(self, raw):
       """各センサーの黒さ 0(白)〜1(黒)。"""
       out = []
       for i in range(3):
           w = self.cal.white[i]
           b = self.cal.black[i]
           span = w - b
           if span < 5:
               span = 5
           n = clamp((raw[i] - b) / span, 0.0, 1.0)
           out.append(1.0 - n)
       return out


   def is_silver(self, i, v):
       return v >= self.cal.silver_th(i)


   def bump(self):
       """バンパーが BUMP_CONFIRM_MS 以上押され続けたら True。"""
       try:
           if CFG.BUMP_FORCE > 0:
               p = force_sensor.force(CFG.P_BUMP) >= CFG.BUMP_FORCE
           else:
               p = force_sensor.pressed(CFG.P_BUMP)
           self.bump_fail = 0
       except Exception:
           self.bump_fail += 1
           if self.bump_fail > CFG.SENSOR_FAIL_MAX:
               raise RunError("BUMPER_FAIL")
           p = False
       if p:
           if self.bump_since is None:
               self.bump_since = now()
           return since(self.bump_since) >= CFG.BUMP_CONFIRM_MS
       self.bump_since = None
       return False


   def rgb(self, i):
       try:
           r, g, b, _i = color_sensor.rgbi(CS_PORTS[i])
           return r, g, b
       except Exception:
           return 0, 0, 0


   def classify_one(self, i, dk):
       """1個のセンサーで 'G'(緑) / 'K'(黒) / None。dk=その黒さ。"""
       r, g, b = self.rgb(i)
       s = r + g + b
       if s >= CFG.MIN_RGB_SUM and (g / s) >= self.cal.green_th(i) and g > r * CFG.G_OVER_R:
           return "G"
       if dk >= CFG.BLACK_DARK:
           return "K"
       return None


   def classify(self, raw):
       """3センサー総合。矛盾(緑と黒が同時)はNone。"""
       d = self.dark(raw)
       got_g = False
       got_k = False
       for i in range(3):
           if d[i] < CFG.VICT_ANOM_DARK:
               continue
           k = self.classify_one(i, d[i])
           if k == "G":
               got_g = True
           elif k == "K":
               got_k = True
       if got_g and not got_k:
           return "G"
       if got_k and not got_g:
           return "K"
       return None




# =====================================================================
# 5. 自己位置 (ジャイロ + エンコーダ)
# =====================================================================
class Pose:
   def __init__(self):
       self.h = 0.0            # 方位(累積, 度, 左が正)
       self.h_enc = 0.0        # エンコーダ由来の方位(ジャイロ検証用)
       self.x = 0.0
       self.y = 0.0
       self.travel = 0.0        # 前進距離の累積(mm, 後退は減る)
       self.pitch = 0.0
       self.gyro_ok = True
       self.glitch = 0
       self.acc_g = 0.0        # ジャイロ/エンコーダ方位の符号照合用の累積
       self.acc_e = 0.0
       self.th_e = 25.0        # 符号判定のしきい値(エンコーダ方位 / ジャイロ)
       self.th_g = 10.0
       self.flip_event = False    # 走行中に符号を反転した(目標方位が無効になった)
       self._last_yaw = None
       self._el = enc_l()
       self._er = enc_r()


   def _sign_flipped(self, dg, de):
       """エンコーダ方位が25°動く間にジャイロが逆向きに10°以上動いたら YAW_SIGN を反転する。"""
       if not CFG.AUTO_YAW_SIGN:
           return False
       self.acc_g += dg
       self.acc_e += de
       if abs(self.acc_e) < self.th_e:
           return False
       flipped = False
       if self.acc_g * self.acc_e < 0 and abs(self.acc_g) > self.th_g:
           CFG.YAW_SIGN = -CFG.YAW_SIGN
           self._last_yaw = None
           self.flip_event = True
           flipped = True
           print("YAW_SIGN を反転しました ->", CFG.YAW_SIGN, " (CFGの値も書き換えてください)")
       self.acc_g = 0.0
       self.acc_e = 0.0
       return flipped


   def update(self):
       el = enc_l()
       er = enc_r()
       dl = (el - self._el) / CFG.DEG_PER_MM
       dr = (er - self._er) / CFG.DEG_PER_MM
       self._el = el
       self._er = er
       ds = (dl + dr) / 2.0
       dh_enc = (dr - dl) / CFG.TRACK_EFF_MM * RAD2DEG
       self.h_enc += dh_enc
       dh = dh_enc
       if self.gyro_ok:
           try:
               yaw, pitch, _roll = motion_sensor.tilt_angles()
               y = yaw / 10.0 * CFG.YAW_SIGN
               self.pitch = pitch / 10.0
               if self._last_yaw is None:
                   self._last_yaw = y
               dg = wrap180(y - self._last_yaw)
               self._last_yaw = y
               if abs(dg) > CFG.GYRO_JUMP_DEG:
                   self.glitch += 1
                   if self.glitch >= CFG.GYRO_GLITCH_MAX:
                       self.gyro_ok = False
               else:
                   self.glitch = 0
                   dh = dg
                   if self._sign_flipped(dg, dh_enc):
                       self.h = self.h_enc        # 過去分はエンコーダ方位で置き換え
                       dh = 0.0
           except Exception:
               self.gyro_ok = False
       self.h += dh
       rad = (self.h - dh / 2.0) * DEG2RAD
       self.x += ds * math.cos(rad)
       self.y += ds * math.sin(rad)
       self.travel += ds




# =====================================================================
# 6. ロボット本体
# =====================================================================
class Robot:
   def __init__(self):
       self.cal = Cal()
       self.sens = Sensors(self.cal)
       self.pose = Pose()
       self.t_run0 = now()
       self.t_zone0 = now()
       self.last_side = 1
       self.avoid_next = CFG.AVOID_FIRST
       self.victims = []        # [(x, y, kind)]世界座標(mm)
       self.zx0 = 0.0
       self.zy0 = 0.0
       self.zone_h0 = 0.0
       self.in_zone = False
       self.after_run = False
       self.err = ""
       self.cnt_line = 0
       self.cnt_silver = 0
       self.cnt_lr = 0
       self.vk = None
       self.vc = 0
       self.pending = None


   # ---------------- 共通ガード ----------------
   def guard(self):
       if since(self.t_run0) > CFG.RUN_MAX_MS:
           stop_all()
           raise RunError("RUN_TIMEOUT")
       if self.pose.flip_event:
           # 走行中にジャイロの向きが反転 → 保存済みの目標方位が無効。止まって再スタートさせる
           stop_all()
           self.pose.flip_event = False
           raise RunError("YAW_SIGN_FLIPPED(再スタートで直ります)")


   def gyro_sign_check(self):
       """スタート直後: 左へ→右へ小さく回し、ジャイロとエンコーダの回転方向が一致するか確認。"""
       if not (CFG.START_SIGN_CHECK and CFG.AUTO_YAW_SIGN and self.pose.gyro_ok):
           return
       p = self.pose
       p.th_e = 12.0
       p.th_g = 4.0
       for sgn in (1, -1):
           t0 = now()
           while since(t0) < CFG.CHECK_MS:
               drive(-CFG.CHECK_V * sgn, CFG.CHECK_V * sgn)# +:左旋回 / -:右旋回で元の向きへ
               p.update()
               pause(CFG.LOOP_MS)
           stop_all()
           pause(60)
           p.update()
       p.th_e = 25.0
       p.th_g = 10.0
       p.acc_g = 0.0
       p.acc_e = 0.0
       p.flip_event = False
       p.h = p.h_enc = 0.0
       p.x = p.y = p.travel = 0.0


   def reset_counters(self):
       self.cnt_line = 0
       self.cnt_silver = 0
       self.cnt_lr = 0
       self.vk = None
       self.vc = 0


   # ---------------- 走行プリミティブ ----------------
   def drive_straight(self, mm, v, hold=None, cb=None):
       """mm 進む(負で後退)。hold=保持する方位。cb()が真を返したら中断し、その値を返す。"""
       sign = 1 if mm >= 0 else -1
       tgt = abs(mm)
       self.pose.update()
       if hold is None:
           hold = self.pose.h
       p0 = self.pose.travel
       t0 = now()
       limit = int(tgt * CFG.DEG_PER_MM / max(v, 40.0) * 2500 + 2500)
       reason = "done"
       while True:
           self.guard()
           self.pose.update()
           if (self.pose.travel - p0) * sign >= tgt:
               break
           if cb is not None:
               r = cb()
               if r:
                   reason = r
                   break
           if since(t0) > limit:
               stop_all()
               raise RunError("DRIVE_TIMEOUT")
           err = wrap180(hold - self.pose.h)
           corr = clamp(CFG.KH * err, -CFG.KH_MAX, CFG.KH_MAX)
           vv = v * sign
           drive(vv - corr, vv + corr)
           pause(CFG.LOOP_MS)
       stop_all()
       self.pose.update()
       return reason


   def turn_to(self, target, vmax=None):
       """方位 target(度)へその場旋回。ジャイロ凍結を検知したらエンコーダ方位に切替。"""
       if vmax is None:
           vmax = CFG.V_TURN_MAX
       self.pose.update()
       t0 = now()
       h_start = self.pose.h
       he_start = self.pose.h_enc
       ok = 0
       while True:
           self.guard()
           self.pose.update()
           err = wrap180(target - self.pose.h)
           if abs(err) <= CFG.TURN_TOL_DEG:
               ok += 1
               stop_all()
               if ok >= 3:
                   break
               pause(CFG.LOOP_MS)
               continue
           ok = 0
           el = since(t0)
           if (self.pose.gyro_ok and el > CFG.TURN_STALL_MS
                   and abs(self.pose.h - h_start) < 3.0
                   and abs(self.pose.h_enc - he_start) > 20.0):
               self.pose.gyro_ok = False    # ジャイロ凍結 → エンコーダで継続
           if el > CFG.TURN_TIMEOUT_MS:
               stop_all()
               raise RunError("TURN_TIMEOUT")
           sp = clamp(CFG.KT * abs(err), CFG.V_TURN_MIN, vmax)
           s = sp if err > 0 else -sp
           drive(-s, s)
           pause(CFG.LOOP_MS)
       stop_all()


   def turn_by(self, delta, vmax=None):
       self.pose.update()
       self.turn_to(self.pose.h + delta, vmax)


   # ---------------- コールバック群 ----------------
   def cb_line_or_silver(self):
       """ギャップ中: ライン再取得 'line' / 銀 'silver'"""
       raw = self.sens.raw()
       d = self.sens.dark(raw)
       if self.sens.is_silver(1, raw[1]):
           self.cnt_silver += 1
       else:
           self.cnt_silver = 0
       if self.cnt_silver >= CFG.SILVER_C_COUNT:
           return "silver"
       if max(d) >= CFG.FOUND_DARK:
           self.cnt_line += 1
       else:
           self.cnt_line = 0
       if self.cnt_line >= CFG.FOUND_COUNT:
           return "line"
       return None


   def cb_bump(self):
       if self.sens.bump():
           return "bump"
       return None


   def cb_bump_or_line(self):
       if self.sens.bump():
           return "bump"
       return self.cb_line_or_silver_line_only()


   def cb_line_or_silver_line_only(self):
       raw = self.sens.raw()
       d = self.sens.dark(raw)
       if max(d) >= CFG.FOUND_DARK:
           self.cnt_line += 1
       else:
           self.cnt_line = 0
       if self.cnt_line >= CFG.FOUND_COUNT:
           return "line"
       return None


   def cb_silver_lr(self):
       raw = self.sens.raw()
       if self.sens.is_silver(0, raw[0]) or self.sens.is_silver(2, raw[2]):
           self.cnt_lr += 1
       else:
           self.cnt_lr = 0
       if self.cnt_lr >= CFG.SILVER_LR_COUNT:
           return "confirm"
       return None


   # ---------------- 状態: ライントレース ----------------
   def state_line(self):
       self.reset_counters()
       integ = 0.0
       e_prev = 0.0
       t_prev = now()
       lost_since = None
       e_last = 0.0
       edge_sign = 1.0
       while True:
           self.guard()
           self.pose.update()
           raw = self.sens.raw()
           d = self.sens.dark(raw)


           # (1) 銀テープ(救助ゾーン入口)
           if self.sens.is_silver(1, raw[1]):
               self.cnt_silver += 1
           else:
               self.cnt_silver = 0
           if self.cnt_silver >= CFG.SILVER_C_COUNT:
               stop_all()
               return "SILVER"


           # (2) 障害物(傾斜中は無視)
           if abs(self.pose.pitch) <= CFG.BUMP_PITCH_IGNORE_DEG and self.sens.bump():
               stop_all()
               return "OBST"


           # (3) ロスト判定
           if max(d) < CFG.LOST_DARK:
               if lost_since is None:
                   lost_since = now()
               elif since(lost_since) >= CFG.LOST_MS:
                   stop_all()
                   return "LOST"
           else:
               lost_since = None


           # (4) 位置推定: 黒さの重心(右が+, mm)
           wl = CFG.W_SIDE
           wc = CFG.W_CENTER
           s = d[0] * wl + d[2] * wl + d[1] * wc
           t_now = now()
           dt = max(time.ticks_diff(t_now, t_prev) / 1000.0, 0.001)
           t_prev = t_now
           if s >= CFG.LINE_MIN_SUM:
               pos = (CFG.X_L * d[0] * wl + CFG.X_R * d[2] * wl) / s
               e = -pos                    # 正=ラインが左 → 左へ曲がる
               if (CFG.USE_C_EDGE and d[0] < CFG.EDGE_SIDE_MAX and d[2] < CFG.EDGE_SIDE_MAX
                       and d[1] > CFG.EDGE_SIDE_MAX):
                   # 左右は白で中央だけ部分的に黒: 向きは直前のずれの向き、量は黒さから推定
                   e = edge_sign * (1.0 - d[1]) * CFG.C_EDGE_MM
               elif abs(e) > 3.0:
                   edge_sign = 1.0 if e > 0 else -1.0
               e_last = e
           else:
               e = e_last
           integ = clamp(integ + e * dt, -50.0, 50.0)
           de = (e - e_prev) / dt
           e_prev = e
           steer = CFG.KP * e + CFG.KI * integ + CFG.KD * de
           steer = clamp(steer, -CFG.STEER_MAX, CFG.STEER_MAX)
           if abs(steer) > 60:
               self.last_side = 1 if steer > 0 else -1


           # (5) 速度: カーブで減速、傾斜で低速
           k = clamp(abs(e) / CFG.E_SLOW_MM, 0.0, 1.0)
           v = CFG.V_NORMAL - (CFG.V_NORMAL - CFG.V_SLOW) * k
           if abs(self.pose.pitch) > CFG.RAMP_PITCH_DEG:
               v = min(v, CFG.V_RAMP)
           vl = v - steer
           vr = v + steer
           if not CFG.ALLOW_REVERSE:
               vl = max(vl, 0)
               vr = max(vr, 0)
           else:
               vl = max(vl, -CFG.V_REV)
               vr = max(vr, -CFG.V_REV)
           drive(vl, vr)
           pause(CFG.LOOP_MS)


   # ---------------- 状態: ロスト(ギャップ/急カーブ) ----------------
   def pivot_search(self, target):
       """target方位へ旋回しながらラインを探す。'line' / 'silver' / 'none'"""
       t0 = now()
       cnt = 0
       csil = 0
       while True:
           self.guard()
           self.pose.update()
           raw = self.sens.raw()
           d = self.sens.dark(raw)
           if self.sens.is_silver(1, raw[1]):
               csil += 1
           else:
               csil = 0
           if csil >= CFG.SILVER_C_COUNT:
               stop_all()
               return "silver"
           if max(d) >= CFG.FOUND_DARK:
               cnt += 1
           else:
               cnt = 0
           if cnt >= CFG.FOUND_COUNT:
               stop_all()
               return "line"
           err = wrap180(target - self.pose.h)
           if abs(err) <= CFG.TURN_TOL_DEG:
               stop_all()
               return "none"
           sp = clamp(CFG.KT * abs(err), CFG.V_TURN_MIN, CFG.V_PIVOT)
           s = sp if err > 0 else -sp
           drive(-s, s)
           if since(t0) > CFG.PIVOT_TIMEOUT_MS:
               stop_all()
               raise RunError("PIVOT_TIMEOUT")
           pause(CFG.LOOP_MS)


   def state_lost(self):
       self.pose.update()
       h0 = self.pose.h
       first = self.last_side
       # 1) まず直進(ギャップなら再取得、急カーブなら旋回中心がロスト点へ)
       self.reset_counters()
       r = self.drive_straight(CFG.LOST_ADVANCE_MM, CFG.V_GAP, hold=h0, cb=self.cb_line_or_silver)
       if r == "line":
           return "LINE"
       if r == "silver":
           return "SILVER"
       # 2) その場で左右へ旋回して探す
       for sgn in (first, -first):
           r = self.pivot_search(h0 + sgn * CFG.SEARCH_DEG)
           if r == "line":
               return "LINE"
           if r == "silver":
               return "SILVER"
           self.turn_to(h0)
       # 3) 長いギャップ: 残りを直進
       self.reset_counters()
       remain = CFG.GAP_MAX_MM - CFG.LOST_ADVANCE_MM
       r = self.drive_straight(remain, CFG.V_GAP, hold=h0, cb=self.cb_line_or_silver)
       if r == "line":
           return "LINE"
       if r == "silver":
           return "SILVER"
       raise RunError("LOST_LINE")


   # ---------------- 状態: 障害物回避 ----------------
   def choose_avoid_side(self):
       if CFG.AVOID_SIDE != 0:
           return CFG.AVOID_SIDE
       side = self.avoid_next
       self.avoid_next = -side        # 次回は反対側(前回の動作を考慮)
       return side


   def state_obst(self):
       """障害物回避: 後退 → 横へ → 横を通過 → ラインへ戻る。当たったら量を増やしてやり直す。"""
       h0 = self.pose.h
       side = self.choose_avoid_side()
       self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=h0)
       offset = 0.0                # 元のラインから side 方向へずれている量(mm)
       side_need = CFG.AVOID_SIDE_MM
       pass_mm = CFG.OBST_PASS_MM
       flipped = False
       for _attempt in range(CFG.AVOID_RETRY + 1):
           # (1) 横へ避ける
           need = side_need - offset
           if need > 20:
               hd = h0 + side * 90
               self.turn_to(hd)
               p0 = self.pose.travel
               r = self.drive_straight(need, CFG.V_AVOID, hold=hd, cb=self.cb_bump)
               offset += self.pose.travel - p0
               if r == "bump":
                   # 横が塞がれている → 反対側へ切り替える(1回だけ)
                   p1 = self.pose.travel
                   self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=hd)
                   offset += self.pose.travel - p1
                   if flipped:
                       raise RunError("AVOID_BLOCKED")
                   flipped = True
                   side = -side
                   offset = -offset
                   continue
           # (2) 障害物の横を通過
           self.turn_to(h0)
           r = self.drive_straight(pass_mm, CFG.V_AVOID, hold=h0, cb=self.cb_bump)
           if r == "bump":
               self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=h0)
               side_need += CFG.AVOID_EXTRA_MM
               continue
           # (3) ラインへ戻る
           hr = h0 - side * 90
           self.turn_to(hr)
           self.reset_counters()
           p0 = self.pose.travel
           r = self.drive_straight(CFG.RETURN_MAX_MM + max(offset, 0.0), CFG.V_AVOID, hold=hr,
                                   cb=self.cb_bump_or_line)
           offset -= self.pose.travel - p0
           if r == "line":
               # 旋回中心をライン上へ → ライン方向へ向き直る
               self.drive_straight(CFG.AXLE_TO_C_MM, CFG.V_SLOW, hold=hr)
               self.turn_to(h0)
               return "LINE"
           if r == "bump":
               # まだ障害物の横 → 少し下がって、もう少し先まで進んでからやり直す
               p1 = self.pose.travel
               self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=hr)
               offset -= self.pose.travel - p1
               pass_mm = CFG.OBST_EXTRA_PASS_MM
               continue
           raise RunError("AVOID_NO_LINE")
       raise RunError("AVOID_FAIL")


   # ---------------- 状態: 銀テープ → ゾーンへ入る ----------------
   def state_silver(self):
       self.reset_counters()
       h = self.pose.h
       r = self.drive_straight(CFG.SILVER_VERIFY_MM, CFG.V_SLOW, hold=h, cb=self.cb_silver_lr)
       if r != "confirm":
           return "LINE"            # 誤検知
       self.drive_straight(CFG.ZONE_ENTER_MM, CFG.V_SLOW, hold=h)
       self.in_zone = True
       self.zone_h0 = h
       # ゾーン座標: 原点=入口テープ位置(今の位置からENTER分戻した点), +x=進入方向, +y=左
       self.pose.update()
       c = math.cos(h * DEG2RAD)
       s = math.sin(h * DEG2RAD)
       self.zx0 = self.pose.x - CFG.ZONE_ENTER_MM * c
       self.zy0 = self.pose.y - CFG.ZONE_ENTER_MM * s
       self.t_zone0 = now()
       self.victims = []
       return "SEARCH"


   # ---------------- ゾーン座標 ----------------
   def zone_pos(self, fh):
       """入口原点・フレーム方位fhでの (軸方向, 横方向(左が+))"""
       dx = self.pose.x - self.zx0
       dy = self.pose.y - self.zy0
       c = math.cos(fh * DEG2RAD)
       s = math.sin(fh * DEG2RAD)
       return dx * c + dy * s, -dx * s + dy * c


   def sensor_world(self):
       """中央センサーの世界座標"""
       rad = self.pose.h * DEG2RAD
       return (self.pose.x + CFG.AXLE_TO_C_MM * math.cos(rad),
               self.pose.y + CFG.AXLE_TO_C_MM * math.sin(rad))


   # ---------------- 被災者 ----------------
   def known_victim_near(self, wx, wy):
       for (vx, vy, _k) in self.victims:
           if (vx - wx) * (vx - wx) + (vy - wy) * (vy - wy) < CFG.VICT_DEDUP_MM * CFG.VICT_DEDUP_MM:
               return True
       return False


   def victim_check(self, raw):
       d = self.sens.dark(raw)
       if max(d) < CFG.VICT_ANOM_DARK:
           self.vk = None
           self.vc = 0
           return False
       k = self.sens.classify(raw)
       if k is None:
           self.vk = None
           self.vc = 0
           return False
       if k == self.vk:
           self.vc += 1
       else:
           self.vk = k
           self.vc = 1
       if self.vc >= CFG.VICT_CONFIRM:
           wx, wy = self.sensor_world()
           if self.known_victim_near(wx, wy):
               return False
           self.pending = k
           return True
       return False


   def blink(self, c, n):
       for _ in range(n):
           lamp(c)
           pause(500)
           lamp(None)
           pause(500)


   def handle_victim(self):
       """停止 → 再確認 → 色に応じたパフォーマンス(5秒)。同じ被災者は位置で記録。"""
       kind = self.pending
       stop_all()
       pause(250)
       votes = 0
       for _ in range(CFG.VICT_RECHECK):
           if self.sens.classify(self.sens.raw()) == kind:
               votes += 1
           pause(30)
       wx, wy = self.sensor_world()
       if votes >= CFG.VICT_RECHECK_OK:
           self.blink("G" if kind == "G" else "R", 5)
           self.victims.append((wx, wy, kind))
       else:
           # 色が確定できない → 無理にパフォーマンスしない(誤識別は減点)
           self.victims.append((wx, wy, "?"))
       self.vk = None
       self.vc = 0
       self.pending = None


   # ---------------- 探索の走行 ----------------
   def cb_search(self):
       if since(self.t_run0) > CFG.RUN_MAX_MS - CFG.EXIT_RESERVE_MS:
           return "timeout"
       if since(self.t_zone0) > CFG.SEARCH_MAX_MS:
           return "timeout"
       raw = self.sens.raw()
       if self.sens.is_silver(1, raw[1]):
           self.cnt_silver += 1
       else:
           self.cnt_silver = 0
       if self.cnt_silver >= 2:
           return "tape"
       if self.sens.bump():
           return "bump"
       if self.victim_check(raw):
           return "victim"
       return None


   def drive_scan(self, mm, v, hold):
       """前進しながら被災者を探す。被災者はその場で処理して続行。"""
       left = mm
       self.reset_counters()
       while True:
           p0 = self.pose.travel
           r = self.drive_straight(left, v, hold=hold, cb=self.cb_search)
           left -= abs(self.pose.travel - p0)
           if r == "victim":
               self.handle_victim()
               if left < 20:
                   return "done"
               continue
           return r


   def move_to_lat(self, fh, target):
       """フレームfhでの横位置 target(mm)へ移動(壁沿いなど空きがある所で使う)。"""
       _a, lat = self.zone_pos(fh)
       dy = target - lat
       if abs(dy) < 25:
           return
       h = fh + 90 if dy > 0 else fh - 90
       self.turn_to(h)
       self.drive_scan(abs(dy), CFG.V_SEARCH, h)


   def sweep(self, fh):
       """軸fhに沿ったレーン往復(蛇行)。完了で 'done'、時間切れで 'timeout'。"""
       self.pose.update()
       heading = fh if abs(wrap180(fh - self.pose.h)) <= 90 else fh + 180
       side = CFG.SEARCH_FIRST_SIDE
       flips = 0
       _a, lat0 = self.zone_pos(fh)
       lane = 0
       self.turn_to(heading)
       while lane < CFG.MAX_LANES:
           r = self.drive_scan(CFG.LANE_MAX_MM, CFG.V_SEARCH, heading)
           if r == "timeout":
               return "timeout"
           lane += 1
           self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=heading)
           shift_h = fh + side * 90
           self.turn_to(shift_h)
           r2 = self.drive_scan(CFG.LANE_MM, CFG.V_SEARCH, shift_h)
           if r2 == "timeout":
               return "timeout"
           if r2 in ("bump", "tape"):
               # 側壁に到達
               self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=shift_h)
               if flips >= 1:
                   return "done"
               flips += 1
               side = -side
               self.move_to_lat(fh, lat0 + side * CFG.LANE_MM)
           heading = heading + 180
           self.turn_to(heading)
       return "done"


   def state_search(self):
       if not self.in_zone:
           raise RunError("NOT_IN_ZONE")
       h0 = self.zone_h0
       r = self.sweep(h0)
       if r != "timeout" and len(self.victims) == 0 and CFG.SECOND_PASS:
           r = self.sweep(h0 + 90)
       found = 0
       for v in self.victims:
           if v[2] != "?":
               found += 1
       if found == 0 and not CFG.EXIT_WITHOUT_VICTIM:
           raise RunError("NO_VICTIM")
       return "EXIT"


   # ---------------- 脱出 ----------------
   def cb_exit(self):
       raw = self.sens.raw()
       if self.sens.is_silver(1, raw[1]):
           self.cnt_silver += 1
       else:
           self.cnt_silver = 0
       if self.cnt_silver >= 2:
           return "tape"
       if self.sens.bump():
           return "bump"
       return None


   def state_exit(self):
       h0 = self.zone_h0
       back = h0 + 180
       offsets = [0]
       for k in range(1, CFG.EXIT_PROBE_N + 1):
           offsets.append(k * CFG.EXIT_PROBE_STEP_MM)
           offsets.append(-k * CFG.EXIT_PROBE_STEP_MM)
       for y_t in offsets:
           self.move_to_lat(h0, y_t)
           self.turn_to(back)
           self.reset_counters()
           r = self.drive_straight(CFG.LANE_MAX_MM, CFG.V_SEARCH, hold=back, cb=self.cb_exit)
           if r == "tape":
               self.drive_straight(CFG.EXIT_CLEAR_MM, CFG.V_SLOW, hold=back)
               stop_all()
               pause(500)
               self.blink("G", 10)
               lamp(None)
               return "DONE"
           if r == "bump":
               self.drive_straight(-CFG.BACK_MM, CFG.V_BACK, hold=back)
       raise RunError("EXIT_FAIL")


   # ---------------- 走行全体 ----------------
   def reset_run(self):
       stop_all()
       lamp(None)
       matrix_clear()
       self.pose = Pose()
       self.pose.update()
       self.t_run0 = now()
       self.t_zone0 = now()
       self.victims = []
       self.in_zone = False
       self.err = ""
       self.avoid_next = CFG.AVOID_FIRST
       self.reset_counters()
       try:
           self.gyro_sign_check()
       except RunError:
           pass


   def run_mission(self):
       self.reset_run()
       state = "LINE"
       try:
           while state != "DONE":
               if state == "LINE":
                   state = self.state_line()
               elif state == "LOST":
                   state = self.state_lost()
               elif state == "OBST":
                   state = self.state_obst()
               elif state == "SILVER":
                   state = self.state_silver()
               elif state == "SEARCH":
                   state = self.state_search()
               elif state == "EXIT":
                   state = self.state_exit()
               else:
                   raise RunError("BAD_STATE")
               log("state ->", state)
       except RunError as e:
           self.err = str(e)
           print("STOP:", self.err)
       except Exception as e:
           self.err = "EXC"
           print("EXC:", repr(e))
       finally:
           stop_all()
           lamp(None)
       self.after_run = True
       return self.err


   # ---------------- 校正ウィザード ----------------
   def sample(self, i, n=25):
       pt = CS_PORTS[i]
       sr = 0.0
       sg = 0.0
       ss = 0.0
       for _ in range(n):
           sr += color_sensor.reflection(pt)
           r, g, b, _i = color_sensor.rgbi(pt)
           ss += r + g + b
           sg += g
           pause(10)
       return sr / n, (sg / ss if ss > 0 else CFG.DEF_WHITE_GR)


   def calibrate(self):
       """左ボタン=測定 / 右ボタン=スキップ(既定値のまま)。点灯ドット数=ステップ番号。"""
       steps = ["白床(3個とも白の上)", "黒(中央)", "黒(左)", "黒(右)", "銀テープ(中央)", "緑シール(中央)"]
       for n in range(len(steps)):
           matrix_show([(x, 0) for x in range(n + 1)])
           print("STEP", n + 1, steps[n], "左=測定 右=スキップ")
           if wait_press() == "R":
               continue
           if n == 0:
               for i in range(3):
                   v, gr = self.sample(i)
                   self.cal.white[i] = v
                   self.cal.white_gr[i] = gr
           elif n in (1, 2, 3):
               i = {1: 1, 2: 0, 3: 2}[n]
               v, _g = self.sample(i)
               self.cal.black[i] = v
           elif n == 4:
               v, _g = self.sample(1)
               diff = v - self.cal.white[1]
               for i in range(3):
                   self.cal.silver[i] = self.cal.white[i] + diff
           elif n == 5:
               _v, gr = self.sample(1)
               self.cal.green_gr = gr
       matrix_show([(2, 2)])
       print("CAL white", self.cal.white, "black", self.cal.black, "silver", self.cal.silver,
           "white_gr", self.cal.white_gr, "green_gr", self.cal.green_gr)


   # ---------------- 起動後の操作 ----------------
   def ui_loop(self):
       while True:
           if self.after_run:
               matrix_clear()                # 走行後は表示を出さない(ランプ常時消灯の規定)
               print("RESTART: 右ボタンで再スタート(校正は走行前のみ)")
               if wait_press() == "R":
                   self.run_mission()
               continue
           matrix_show([(2, 2)])
           print("READY  左=校正  右=スタート  ver", CFG.VERSION)
           b = wait_press()
           if b == "L":
               self.calibrate()
           else:
               self.run_mission()




# =====================================================================
# 7. 診断モード / 起動
# =====================================================================
def diag_sensor():
   cal = Cal()
   sens = Sensors(cal)
   pose = Pose()
   while True:
       pose.update()
       raw = sens.raw()
       r, g, b = sens.rgb(1)
       print("refl L,C,R=", raw, " rgb(C)=", (r, g, b), " yaw=", round(pose.h, 1),
           " pitch=", round(pose.pitch, 1), " bump=", force_sensor.pressed(CFG.P_BUMP))
       pause(250)




def diag_motor():
   """左→右→両方の順に回す。「前=バンパー側」へ動くかを目で確認する。
   左だけ前進 → ロボットは右へ曲がる(右回り)。右だけ前進 → 左へ曲がる。
   どちらかがバンパーと逆(後ろ)へ動いたら、その側の SIGN を反転する。"""
   print("DIAG_MOTOR 1/3: 左トラックだけ前進(+)→ 正しければ バンパー側へ進み 右へ曲がる")
   motor.run(CFG.P_ML, int(200 * CFG.SIGN_L))
   pause(1200)
   stop_all()
   print("enc L(前進が正) =", enc_l(), " (負なら SIGN_L と実際の向きが食い違い)")
   pause(1000)
   print("DIAG_MOTOR 2/3: 右トラックだけ前進(+)→ 正しければ バンパー側へ進み 左へ曲がる")
   motor.run(CFG.P_MR, int(200 * CFG.SIGN_R))
   pause(1200)
   stop_all()
   print("enc R(前進が正) =", enc_r())
   pause(1000)
   e0l = enc_l()
   e0r = enc_r()
   print("DIAG_MOTOR 3/3: 両方720deg前進 → 進んだ距離[mm]を定規で測り DEG_PER_MM = 720 / 距離")
   drive(250, 250)
   while (enc_l() - e0l) < 720 and (enc_r() - e0r) < 720:
       pause(5)
   stop_all()
   print("done  encL=", enc_l() - e0l, " encR=", enc_r() - e0r)




def diag_turn():
   """左に90度×4(=左回りに1周)。ちょうど1周するか、ジャイロの符号が合っているか確認する。
   終了時に TRACK_EFF_MM の補正案を表示する(エンコーダ方位がジャイロと一致するように)。"""
   r = Robot()
   r.pose = Pose()
   r.pose.update()
   g0 = r.pose.h
   e0 = r.pose.h_enc
   for _ in range(4):
       r.turn_by(90)
       print("gyro yaw =", round(r.pose.h, 1), " enc yaw =", round(r.pose.h_enc, 1),
           " gyro_ok =", r.pose.gyro_ok, " YAW_SIGN =", CFG.YAW_SIGN)
       pause(800)
   stop_all()
   dg = r.pose.h - g0
   de = r.pose.h_enc - e0
   if abs(de) > 1.0:
       print("TRACK_EFF_MM の補正案 =", round(CFG.TRACK_EFF_MM * de / dg, 1) if dg else "?",
           " (今=", CFG.TRACK_EFF_MM, ")実機が実際に1周(360°)したかも目で確認")




def start():
   stop_all()
   lamp(None)
   if MODE == "DIAG_SENSOR":
       diag_sensor()
   elif MODE == "DIAG_MOTOR":
       diag_motor()
   elif MODE == "DIAG_TURN":
       diag_turn()
   else:
       Robot().ui_loop()




def main():
   try:
       start()
   finally:
       stop_all()
       lamp(None)




try:
   RCJ_SIM                    # シミュレーター(test_sim.py)から読み込む時だけ定義される
except NameError:
   main()