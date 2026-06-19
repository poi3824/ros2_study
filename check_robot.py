import rclpy
import DR_init

# for single robot
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
VELOCITY, ACC = 30, 30

DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

def main(args=None):
    rclpy.init(args=args)
    node =rclpy.create_node("check_status", namespace=ROBOT_ID)

    DR_init.__dsr__node = node

    try:
        from DSR_ROBOT2 import (
            movej,
            get_current_posj,
            get_current_posx,
            movel
            

        )
    
        from DR_common2 import (
            posj,
            posx,
            


    )

    except ImportError as e:
        print(f'Error importing DSR_ROBOT2 :{e}')
        return

    home_p = posj(0, 0, 90, 0, 90, 0)
    movej(home_p, vel=100, acc=100)

    cur_posj = get_current_posj()
    print("posj: {}".format(str(cur_posj)))

    home_p = posx(400, 200, 300, 0, 180, 0)
    movel(home_p, 50, 50)

    cur_posx, sol =get_current_posx()
    print("posj: {}".format(str(cur_posx)))

    
    rclpy.shutdown()

if __name__ == '__main__':
    main()