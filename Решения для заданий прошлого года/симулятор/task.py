import cv2
import pymurapi as mur
import math
import numpy as np
import asyncio
import sys
import time

auv = mur.mur_init()

# диапазоны цветов в формате HSV
colors = {
    'blue': ((105, 50, 50), (135, 255, 255)),  
    'green': ((40, 50, 50), (85, 255, 255)),
    'red': ((150, 50, 50), (180, 255, 150)),
    'orange': ((0, 50, 50), (40, 255, 255)),
    'yellow': ((20, 50, 50), (40, 255, 255)),
    'black': ((0, 0, 0), (180, 255, 30)),
    'magenta':((140, 50, 50), (160,255, 255)),
    'white':((0, 0, 150), (0, 50, 255)),
}


# класс ПД-регулятора
class PD(object):
    _kp = 0.0
    _kd = 0.0
    _prev_error = 0.0
    _timestamp = 0

    def __init__(self):
        pass

    def set_p_gain(self, value):
        self._kp = value

    def set_d_gain(self, value):
        self._kd = value

    def process(self, error):
        timestamp = int(round(time.time() * 1000))

        try:
            output = self._kp * error + self._kd / (timestamp - self._timestamp) * (error - self._prev_error)
            self._timestamp = timestamp
            self._prev_error = error
            return output
        except ZeroDivisionError:
            return 0

# ограничение максимального и минимального значения
def clamp(v, max_v, min_v):
    return max(min(v, max_v), min_v)

# регулятор по глубине
async def keep_depth(depth_to_set):
    try:
        error =  auv.get_depth() - depth_to_set
        output = keep_depth.regulator.process(error)
        output = clamp(output, 40, -40)

        auv.set_motor_power(2, output)
        auv.set_motor_power(3, output)
    except AttributeError:
        keep_depth.regulator = PD()
        keep_depth.regulator.set_p_gain(40)
        keep_depth.regulator.set_d_gain(40)

# регулятор по курсу
async def keep_yaw(yaw_to_set, speed=0):
    if task.stop_keep_yaw == False:
        def clamp_to180(angle):
            return (angle + 360) % 360 - 360 if angle > 180 else angle

        try:
            error = auv.get_yaw() - yaw_to_set
            error = clamp_to180(error)
            output = keep_yaw.regulator.process(error)
            output = clamp(output, 25, -25)
            auv.set_motor_power(0, clamp((speed - output), 25, -25))
            auv.set_motor_power(1, clamp((speed + output), 25, -25))
        except AttributeError:
            keep_yaw.regulator = PD()
            keep_yaw.regulator.set_p_gain(0.5)
            keep_yaw.regulator.set_d_gain(0.6)
    else:
        return

# проверка корректности курса
def yaw_correct():
    if abs(task.target_yaw - auv.get_yaw()) < 2.0:
        task.check_yaw += 1
        if task.check_yaw > 70:
            return True
    else:
        task.check_yaw = 0
        return False 
    
# движение вперед
def auv_move_forward(speed, seconds=0.001):
    auv.set_motor_power(0, speed)
    auv.set_motor_power(1, speed)
    time.sleep(seconds)

# остановка аппарата
def stop_auv():
    for i in range(5):
        auv.set_motor_power(i, 0)
    time.sleep(0.01)

# поиск контура по цвету
def find_contours(img, color):
    img = cv2.resize(img, (0,0), fx=0.5, fy=0.5) # уменьшение картинки в два раза в целях 
    img_hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    img_mask = cv2.inRange(img_hsv, color[0], color[1])
    contours, _ = cv2.findContours(img_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return contours

# получение площади контура и координат его центра
def contour_features(img, color):
    contours = find_contours(img, color)
    if not contours:
        return False, 0, 0, 0
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 75:
            return False, 0, 0, 0
        moments = cv2.moments(cnt)
        try:
            x = int(moments['m10'] / moments['m00'])
            y = int(moments['m01'] / moments['m00'])
            return True, x*2, y*2, area*2
        except ZeroDivisionError:
            return False, 0, 0, 0


# фукнции для корректировки положения аппарата относительно координат контура на изображении с камер
async def vertical_move(y, p_gain=0.1, d_gain=0.2):
    y_error = y - (240 / 2)
    try:
        if abs(y_error) < 15:
            auv.set_motor_power(2, 0)
            auv.set_motor_power(3, 0)
            return True
        else:
            output_vert = vertical_move.regulator_vertical.process(y_error)
            output_vert = clamp(output_vert, 10, -10)
            auv.set_motor_power(2, -output_vert)
            auv.set_motor_power(3, -output_vert)
            return False
    except AttributeError:
        vertical_move.regulator_vertical = PD()
        vertical_move.regulator_vertical.set_p_gain(p_gain)
        vertical_move.regulator_vertical.set_d_gain(d_gain)
        return False

async def side_move(x, max_speed=10):
    x_error = x - (320 / 2)
    try:
        if abs(x_error) < 15: 
            auv.set_motor_power(4, 0)
            return True
        else:
            output_side = side_move.regulator_side.process(x_error)
            output_side = clamp(output_side, max_speed, -max_speed)
            auv.set_motor_power(4, -output_side)
            
            return False
    except AttributeError:
        side_move.regulator_side = PD()
        side_move.regulator_side.set_p_gain(0.2)
        side_move.regulator_side.set_d_gain(1)
        return False

async def horizontal_move(y, y_to_set=120, p_gain=0.1, d_gain=1, max_speed=25):
    y_error = y - y_to_set
    try:
        if abs(y_error) < 10:
            auv.set_motor_power(0, 0)
            auv.set_motor_power(1, 0)
            task.is_stabilized+= 1
            if task.is_stabilized > 25:
                task.stop_keep_yaw = False
                return True
        else:
            task.stop_keep_yaw = True
            task.is_stabilized = 0
            output_side = horizontal_move.regulator_hor.process(y_error)
            output_side = clamp(output_side, max_speed, -max_speed)
            auv.set_motor_power(0, -output_side)
            auv.set_motor_power(1, -output_side)
            return False
    except AttributeError:
        horizontal_move.regulator_hor = PD()
        horizontal_move.regulator_hor.set_p_gain(p_gain)
        horizontal_move.regulator_hor.set_d_gain(d_gain)
        return False


async def vert_and_side_move(x, y, accuracy=7):
    side = await side_move(x)
    vert = await vertical_move(y)
    if vert == True and side == True:
        task.is_stabilized+=1
        if task.is_stabilized > accuracy:
            return True
    else:
        task.is_stabilized = 0
    return False


# движение перпендикулярно синей линии
async def move_to_line(img, y_to_set, speed=0):
    task.stop_keep_yaw = True
    image = img[:, 250:300]
    found, x, y, area = contour_features(image, colors['blue'])
    if found:
        centred = await horizontal_move(y, y_to_set, p_gain=0.3)
        if centred:
            task.stop_keep_yaw = False
            return True
    else:
        auv.set_motor_power(0, speed)
        auv.set_motor_power(1, speed)


''' 1. Дефектоскопия '''

# поиск самого большого повреждения
# когда координата X повреждения находится примерно в центре изображения необходимо вызвать функцию find_big_square()
# переменные task.prev_x и task.curr_x нужны для того, чтобы при появлении новой фигуры в кадре вызывать функцию find_big_square() только раз
async def biggest_damage(image):
    _, x, _, _ = contour_features(image, colors['orange']) 

    if 180 > x > 140:
        task.curr_x = True
        if task.prev_x == False and task.curr_x == True:
            task.contour_count  += 1
            shoot = find_big_square(image)
            task.curr_x = False
            await asyncio.sleep(0.5)
            return shoot
    else:
        task.curr_x = False

    task.prev_x = task.curr_x
    return 0

# запись ширины контура в список
# если в списке пять элементов, то происходит поиск бОльшего из них
def find_big_square(image):
    contours = find_contours(image, colors['orange'])
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area > 500:
            _, _, w, _ = cv2.boundingRect(cnt)
            task.damage_widths.append(w)
            if task.contour_count  == 5:
                print("Ширина повреждений: ", task.damage_widths)
                max_value = max(task.damage_widths)
                value_index = task.damage_widths.index(max_value)
                task.damage_widths.clear()
                return value_index + 1
    return 0


# выстрелы по розовой мишени 
async def shoot_to_target(img, shoots):
    found, x, y, area = contour_features(img, colors['magenta'])
    if found:
        done = await vert_and_side_move(x, y, accuracy=15)
        if done:
            for i in range(shoots):
                auv.shoot()
                time.sleep(1.5)
            return True

'''
Последовательность действий для дефектоскопии
0. Корректировка курса
1. Движение до синей линии на дне
2. Аппарат движется лагом вправо выполняя поиск самого большого повреждения с помощью вышеперечисленных функций
3. Выстрел n-раз в мишень
'''
async def flaw_detect(front_image, bottom_image):
    task.target_depth = 1.0
    task.target_yaw = -90.0

    if task.current_stage == 0:
        if yaw_correct():
            stop_auv()
            task.current_stage += 1

    if task.current_stage == 1:
        if await move_to_line(bottom_image, 185, -30):
            task.current_stage += 1

    if task.current_stage == 2:
        auv.set_motor_power(4, -60)
        task.shoot_count = await biggest_damage(front_image)
        if task.shoot_count != 0:
            auv.set_motor_power(4, -1)
            task.current_stage += 1

    if task.current_stage == 3:
        if await shoot_to_target(front_image, task.shoot_count):
            task.current_stage = 0
            auv.set_motor_power(4, -40)
            return True

    return False

''' 2. Очистка винтов '''

# центровка аппарата над контуром с помощью движения лагом и всплытия/погружения
# изображение обрезается по заданным координатам, чтобы в кадр не попадало лишнее

async def search_for_contour(img, color, y0=0, y1=240, x0=0, x1=320):
    cropped_img = img[y0:y1, x0:x1]
    found, x, y, _ = contour_features(cropped_img, color)
    if found:
        done = await vert_and_side_move(x + x0, y + y0)
        if done:
            return True

'''
Последовательность действий для очистки винтов
0. Сначала аппарат погружается на заданную глубину
1. Ищет левый винт, ориентируясь на черный центр винта
2. После происходит поиск зеленой лопасти и столкновение с ней
3. Аппарат двигается назад и вправо к правому винту, ориентируясь на синюю полоску на дне
4. Снова поиск зеленой лопасти и столкновение с ней
5. Движение назад до синей линии
'''
async def screws_clean(front_image, bottom_image):
    task.target_depth = 1.8
    task.target_yaw = 0.0

    if task.current_stage == 0:
        auv.set_motor_power(4, 3)
        if auv.get_depth() > 1.75:
            auv.set_motor_power(4, 0)
            task.current_stage += 1

    if task.current_stage == 1:
        if await search_for_contour(front_image, colors['black'], x1=250):
            task.current_stage += 1

    if task.current_stage == 2:
        if await search_for_contour(front_image, colors['green'], x0=70, x1=270):
            auv_move_forward(55, 6)
            task.current_stage += 1

    if task.current_stage == 3:
        auv.set_motor_power(4, -12)
        if await move_to_line(bottom_image, 170, -10):
            task.current_stage += 1

    if task.current_stage == 4:
        found, x, y, area = contour_features(front_image, colors['green'])
        if found:
            auv.set_motor_power(4, 0)
            
        if await search_for_contour(front_image, colors['green']):
            auv_move_forward(55, 6)
            task.current_stage += 1


    if task.current_stage == 5:
        if await move_to_line(bottom_image, 230, -10):
            stop_auv()
            task.current_stage = 0
            return True
        
    return False



''' Последовательность действий для передвижения сзади корабля от задачи 1 к задаче 3 
0. После выстрел в мишень при дефектоскопии аппарат движется вправо лагом до тех пор пока мишень не пропадет из поля зрения
1. Затем поворот на 180 и движение назад
2. Движение до синей полосы
# '''
async def move_behind_boat(front_image, bottom_image):
    task.target_depth = 1.2

    if task.current_stage == 0:
        found, x, y, area = contour_features(front_image, colors['magenta'])
        if not found:
            task.counter += 1

        if task.counter > 30:
            auv.set_motor_power(4, 0)
            time.sleep(1)
            task.current_stage += 1

    if task.current_stage == 1:
        task.target_yaw = 90.0
        if yaw_correct():
            auv_move_forward(-75, 5) 
            task.current_stage += 1

    if task.current_stage == 2:
        if await move_to_line(bottom_image, 140, -20):
            stop_auv()
            task.current_stage = 0
            return True
        
    return False


''' 3. Определение размеров трещины '''

# поиск длины повреждения
# нужно найти ширину желтого и белого контура с помощью функции minAreaRect, которая пытается найти прямоугольник с вращением из контура
# полученные значения ширины нужно разделить, чтобы получить длину повреждения
def get_damage_length(img):
    yellow_length = 0
    white_length = 0

    white_cnt = find_contours(img, colors['white'])
    yellow_cnt = find_contours(img, colors['yellow'])

    for cnt in yellow_cnt:
        rectangle = cv2.minAreaRect(cnt)
        rect_w, rect_h = rectangle[1][0], rectangle[1][1]
        yellow_length = max(rect_w, rect_h)

    for cnt in white_cnt:
        rectangle = cv2.minAreaRect(cnt)
        rect_w, rect_h = rectangle[1][0], rectangle[1][1]
        white_length = max(rect_w, rect_h)

    try:
        return white_length / yellow_length

    except ZeroDivisionError:
        return 0.0

# длину полученную в функции get_damage_length нужно округлить в большую сторону
# затем бинаризировать поулченное число, чтобы не потерять нули в старших разрядах прибавляю 90000
# для удобства записано в список
def get_boat_damage(img):
    num = get_damage_length(img)
    if num > 0.0:
        result = math.ceil(num)
        binary_res = 90000 + int(bin(result)[2:])
        print("Длина повреждения: ", result, " в бинарном виде:", binary_res)

        b = []
        while binary_res > 0:
            b.append(binary_res % 10)
            binary_res = binary_res // 10
        b = b[::-1]

        return b

# движение лагом вправо или влево, до тех пор пока в кадре не остается один зеленый контур
def go_to_one_bin(img, direction=1):
    contours = find_contours(img, colors['green'])
    if (len(contours) > 1):
        auv.set_motor_power(4, direction*25)
        return False
    if (len(contours) == 1):
        auv.set_motor_power(4, 0)
        return True

# сначала аппарат двигается до тех пор пока в кадре не будет одна корзина
# затем центруется над корзиной и вызывает функцию shoot_to_bin
async def find_bin(img):
    if go_to_one_bin(img, -1):
        found, x, y, area = contour_features(img, colors['green'])

        if x + y != 0:
            side_done = await side_move(x)
            hor_done = await horizontal_move(y, p_gain=0.4, d_gain=0.2, max_speed=7)
            if side_done and hor_done and task.bins_count < 5:
                shoot_to_bin(task.damage_list[task.bins_count])
                side_done = False
                hor_done = False

            if task.bins_count > 4:
                return True
    return False

# выстрел в корзину n-раз, затем движение к следующей корзине
def shoot_to_bin(shoot):
    if shoot == 1:
        auv.drop()
        time.sleep(1)
    auv.set_motor_power(4, -30)
    time.sleep(3)
    task.bins_count+=1


'''
Последовательность действий для определения размеров трещины
0. Аппарат двигается вправо лагом
1. С фронтальной камеры происходит поиск желтого квадрата и корректировка положения относительно его центра, 
затем вычисляется длина повреждения и полученное число преобразуется в двоичное
2. Аппарат движется к первой корзине
2. Потом происходит обследование корзин и сбрасывание маркеров в зависимости от длины повреждения
'''
async def crack_size_detect(front_image, bottom_image):
    task.target_yaw = 90.0

    if task.current_stage == 0:
        task.target_depth = 0.9
        auv.set_motor_power(4, -50)
        task.current_stage += 1

    if task.current_stage == 1:        
        if await search_for_contour(front_image, colors['yellow']):
            stop_auv()
            task.damage_list = get_boat_damage(front_image)
            task.current_stage += 1


    if task.current_stage == 2:
        task.target_depth = 3.0
    
        if go_to_one_bin(bottom_image):
            task.current_stage+=1

    if task.current_stage == 3:
        task.target_depth = 3.30

        if await find_bin(bottom_image):
            auv_move_forward(40, 3)
            stop_auv()
            task.current_stage = 0
            return True
    return False

''' 4. Исследование корпуса '''
# движение аппарата лагом вправо до тех пор, пока оражевая стрелка не окажется по центру изорбажения, 
# затем движение вперед вдоль коридора
async def find_hall(img): 
    auv.set_motor_power(4, -30)
    found, x, y, area = contour_features(img, colors['orange'])
    if x != 0:
        side_done = await side_move(x, max_speed=30)
        if side_done:
            auv.set_motor_power(4, 0)
            auv_move_forward(100, 7)
            return True


'''
Последовательность действий для "4. Исследование корпуса" и окончания миссии
0. Сначала аппарат корретирует курс
1. Движение назад до тех пор, пока в кадре не появится синий контур
2. Поиск входа в коридор под корпусом
3. Движение прямо, пока на изображении с донной камеры не появится красный объект. После этого - всплытие
'''
async def find_hall_n_finish(front_image, bottom_image):
    task.target_yaw = 0.0

    if task.current_stage == 0:
        task.target_depth = 3.30
        if yaw_correct():
            task.current_stage += 1

    if task.current_stage == 1:
        auv_move_forward(-60)
        if len(find_contours(bottom_image, colors['blue'])) > 0:
            auv_move_forward(0)
            task.current_stage += 1

    if task.current_stage == 2:
        if await find_hall(front_image):
            task.current_stage += 1

    if task.current_stage == 3:
        task.target_depth = 3.0
        auv_move_forward(75)
        
        if len(find_contours(bottom_image, colors['red'])) > 0:
            auv_move_forward(0)
            auv.set_motor_power(2, 100)
            auv.set_motor_power(3, 100)
            time.sleep(50)
            task.current_stage += 1
            return True
    return False


class TaskVariables(object):
    # общие переменные
    is_stabilized = 0

    current_stage = 0
    counter = 0

    target_depth = 0.0
    target_yaw = 0.0

    check_yaw = 0
    stop_keep_yaw = False

    # для дефектоскопии
    curr_x, prev_x = False, False
    contour_count = 0
    damage_widths = []

    # для определения длины повреждения
    damage_list = []
    bins_count = 1
    shoot_count = 0

    def __init__(self):
        pass

task = TaskVariables()

# вызов регулятора по курсу
async def yaw_process():
    while True:
        await asyncio.create_task(keep_yaw(task.target_yaw))
        await asyncio.sleep(0.01) 

# последовательноть действий в миссии
async def main_process():
    mission = 0
    while True:
        start = time.time()
        front_image = auv.get_image_front()
        bottom_image = auv.get_image_bottom()

        await asyncio.create_task(keep_depth(task.target_depth))

        if mission == 0:
            if await screws_clean(front_image, bottom_image):
                print("Винты очищены")
                mission = 1

        if mission == 1:
            if await flaw_detect(front_image, bottom_image):
                print("Выстрелы в мишень сделаны")
                mission = 2

        if mission == 2:
            if await move_behind_boat(front_image, bottom_image):
                print("Подводный дрифт окончен")
                mission = 3

        if mission == 3:
            if await crack_size_detect(front_image, bottom_image):
                print("Сброс маркеров прошел успешно")
                print("Ура осталось пройти коридор и всплыть")
                mission = 4

        if mission == 4:
            if await find_hall_n_finish(front_image, bottom_image):
                print("Финиш")

        # для того, чтобы asyncio.sleep в конце каждой интерации был одинаковый происходит рассчет длительности выполнения функции
        work_time = time.time() - start

        if work_time >= 0.035:
            work_time = 0

        await asyncio.sleep(0.035 - work_time)
 

async def main():
    # запуск двух корутин
    # первая - корректирует курс, вторая - выполняет миссию
    regulators_task = asyncio.create_task(yaw_process())
    monitor_task = asyncio.create_task(main_process())

    await asyncio.gather(regulators_task, monitor_task)

asyncio.run(main())