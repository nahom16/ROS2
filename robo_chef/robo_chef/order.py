#order class
class Order:
    def __init__(self, order_id, parts, table_number):
        self.order_id = order_id
        self.parts = parts          # list of part ids like [1, 3, 5]
        self.table_number = table_number
        self.state = 'WAITING'      # WAITING, MAKING, DELIVERING, DONE